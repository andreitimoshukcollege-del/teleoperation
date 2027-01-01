// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.Operator
{
    /// <summary>
    /// Whose a hand's pinch is, the pointer's or the clutch's (docs/adr/0034 J6). A pinch the pointer took stays the pointer's until
    /// the hand was seen open. Losing tracking, ROBOT ON or a pointer that is switched off don't open a hand, so none of them
    /// hands a pinch that is still closed to the clutch. One per hand; no clock, no allocation.
    /// </summary>
    public sealed class PinchOwner
    {
        /// <summary>The pinch is the pointer's: the clutch must not engage with it, and lets go if it did in the same frame.</summary>
        public bool PointerHasIt { get; private set; }

        /// <summary>The pointer took this hand's pinch, or still holds it.</summary>
        public void PointerTook() => PointerHasIt = true;

        /// <summary>
        /// One frame of the hand. Open is tracked with the fingertips further apart than both release distances, metres; a distance
        /// that is not a number is not open.
        /// </summary>
        public void See(bool tracked, double distance, double pointerRelease, double clutchRelease)
        {
            if (tracked && distance > pointerRelease && distance > clutchRelease) PointerHasIt = false;
        }
    }
}
