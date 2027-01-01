// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.Operator
{
    /// <summary>
    /// Whose a hand's pinch is, the pointer's or the clutch's (docs/adr/0034 J6). A pinch the pointer took stays the pointer's until
    /// the hand was seen open. Losing tracking, ROBOT ON or a pointer that is switched off don't open a hand, so none of them
    /// hands a pinch that is still closed to the clutch. And what a pinch counts for at the pointer: one that was already closed when
    /// the pointer woke up counts for nothing, and one that came back from lost tracking clicks no button, until the hand was seen
    /// open. One per hand; no clock, no allocation.
    /// </summary>
    public sealed class PinchOwner
    {
        private bool _closed, _counts;

        /// <summary>The hand is pinched, and the pointer may act on it.</summary>
        public bool Pinched => _closed && _counts;

        /// <summary><see cref="Pinched"/> began in this frame.</summary>
        public bool Rising => Closing && _counts;

        /// <summary>The fingers closed in this frame, or were closed when the hand was first looked at, whether or not that counts.</summary>
        public bool Closing { get; private set; }

        /// <summary>A pinch that begins now may click a button: the hand was seen open since the pointer woke up or saw it again.</summary>
        public bool MayClick { get; private set; }

        /// <summary>One frame of the pointer, active or not. Closed below <paramref name="pinch"/>, open again from <paramref name="release"/> on, metres.</summary>
        public void Point(bool active, bool tracked, double distance, double pinch, double release)
        {
            bool was = _closed, seen = active && tracked && !double.IsNaN(distance);
            _closed = seen && distance < (was ? release : pinch);
            Closing = _closed && !was;
            if (!active) _counts = false;
            if (!seen) MayClick = false;
            else if (distance >= release) _counts = MayClick = true;
        }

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
