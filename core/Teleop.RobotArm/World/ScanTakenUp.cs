using Teleop.RobotArm.Types;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.World
{
    /// <summary>
    /// A thing somebody has taken off the real table is out of the simulation at once, but it isn't gone (docs/adr/0041): the headset
    /// goes on drawing it faintly at its last place, with <see cref="Word"/> at it, until it is seen again, wherever that is, or for
    /// <see cref="ShownSeconds"/>. Only a thing the live scan took away counts, not one that is out of sight for another reason, and only
    /// one that was seen before. The faint one is a picture: nothing collides with it and no hand can take it.
    /// <para>The frame that hides the thing and the message that says why come in either order. No clock of its own; allocates nothing.</para>
    /// </summary>
    public sealed class ScanTakenUp
    {
        /// <summary>How long a thing taken up stays faintly in sight. A starting value.</summary>
        public const double ShownSeconds = 10.0;

        /// <summary>What stands at it.</summary>
        public const string Word = "taken up";

        /// <summary>A message that comes before the frame it belongs to holds this long while the thing is still in sight.</summary>
        private const double EarlySeconds = 0.5;

        private bool _seen, _away, _taken;
        private long _awaySince, _takenAt;
        private ObjectPose _last;

        /// <summary>It is drawn faintly, as of the last <see cref="InSight"/> or <see cref="OutOfSight"/>.</summary>
        public bool Showing { get; private set; }

        /// <summary>Where it was last seen.</summary>
        public ObjectPose LastPlace => _last;

        /// <summary>Another scan or another world: nothing has been seen yet.</summary>
        public void Forget() => _seen = _away = _taken = Showing = false;

        /// <summary>The live scan has taken it away.</summary>
        public void TakenAway(long now)
        {
            _taken = true;
            _takenAt = now;
        }

        /// <summary>A frame shows it, at <paramref name="place"/>.</summary>
        public void InSight(in ObjectPose place, long now, long ticksPerSecond)
        {
            _seen = true;
            _away = Showing = false;
            _last = place;
            if (_taken && now - _takenAt > EarlySeconds * ticksPerSecond) _taken = false;
        }

        /// <summary>No frame shows it now.</summary>
        public void OutOfSight(long now, long ticksPerSecond)
        {
            if (!_away)
            {
                _away = true;
                _awaySince = now;
            }

            Showing = _seen && _taken && now - _awaySince <= ShownSeconds * ticksPerSecond;
        }
    }
}
