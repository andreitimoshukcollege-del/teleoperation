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

        /// <summary>Everything was put back to where the real thing was last known to be, or may have been (no answer came).</summary>
        void OnReset(long now);

        /// <summary>
        /// The headset asked to move this thing or to put it back, or that was answered. It never waits for a correction: the simulation
        /// does what it is told in order, so the hand's move, sent after it, stands.
        /// </summary>
        void OnHand(int index, long now);

        /// <summary>Every tick, after the state if there was one. <paramref name="send"/> is null when nobody is subscribed.</summary>
        void OnTick(long now, Action<byte[], int>? send)
        {
        }
    }
}
