using Teleop.RobotArm.Operator;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.Bridge
{
    /// <summary>One hand's <see cref="PinchOwner"/> for the app's scripts, which don't know Teleop.RobotArm.</summary>
    public sealed class PointerPinch
    {
        private readonly PinchOwner _owner = new PinchOwner();

        public bool PointerHasIt => _owner.PointerHasIt;

        public bool Pinched => _owner.Pinched;

        public bool Rising => _owner.Rising;

        public bool Closing => _owner.Closing;

        public bool MayClick => _owner.MayClick;

        public void Point(bool active, bool tracked, float distance, float pinch, float release) => _owner.Point(active, tracked, distance, pinch, release);

        public void PointerTook() => _owner.PointerTook();

        public void See(bool tracked, float distance, float pointerRelease, float clutchRelease) => _owner.See(tracked, distance, pointerRelease, clutchRelease);
    }
}
