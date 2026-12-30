using System;
using Teleop.RobotArm.World;

namespace Teleop.RobotHost.World
{
    /// <summary>Who follows the simulated world beside <see cref="WorldHost"/> and changes things in it: the live scan's corrections (docs/adr/0041).</summary>
    public interface IWorldFollower
    {
        /// <summary>
        /// Every state of the simulation, before the world frame with number <paramref name="frame"/> that shows it goes out.
        /// <paramref name="send"/> is null when nobody is subscribed.
        /// </summary>
        void OnState(long now, long sensedTicks, uint frame, ReadOnlySpan<ObjectPose> things, Action<byte[], int>? send);

        /// <summary>The whole table was put back to the scan, or may have been (no answer came).</summary>
        void OnReset(long now);

        /// <summary>The headset asked to move this thing or to put it back, or that was answered.</summary>
        void OnHand(int index, long now);

        /// <summary>Whether a correction of this thing is under way: a hand must not move it now.</summary>
        bool IsCorrecting(byte id);
    }
}
