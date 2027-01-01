using System;
using Teleop.RobotArm.Operator;

namespace Teleop.RobotArm.Tests.Operator
{
    public class PinchOwnerTests
    {
        private const double PointerRelease = 0.035, ClutchRelease = 0.03;

        private static void See(PinchOwner p, double distance, bool tracked = true) => p.See(tracked, distance, PointerRelease, ClutchRelease);

        [Fact]
        public void APinchThePointerNeverTookIsFree()
        {
            var p = new PinchOwner();
            See(p, 0.1);
            See(p, 0.01);
            Assert.False(p.PointerHasIt);
        }

        // The pinch on ROBOT ON: the pointer is switched off in the next frame, and the fingers are still closed.
        [Fact]
        public void APinchThePointerTookStaysItsWhileTheHandIsClosed()
        {
            var p = new PinchOwner();
            See(p, 0.018);
            p.PointerTook();
            for (int i = 0; i < 1000; i++)
            {
                See(p, i % 2 == 0 ? 0.005 : 0.034); // wider than the clutch's release, not than the pointer's
                Assert.True(p.PointerHasIt);
            }

            See(p, 0.036);
            Assert.False(p.PointerHasIt);
            See(p, 0.01);
            Assert.False(p.PointerHasIt); // the next pinch is an ordinary one
        }

        [Fact]
        public void LosingTrackingIsNotOpen()
        {
            var p = new PinchOwner();
            p.PointerTook();
            See(p, double.NaN, tracked: false);
            See(p, 0.2, tracked: false);
            See(p, double.NaN);
            See(p, 0.01);
            Assert.True(p.PointerHasIt);
        }

        [Fact]
        public void OpenIsPastTheLargerOfTheTwoReleaseDistances()
        {
            var p = new PinchOwner();
            p.PointerTook();
            p.See(true, 0.045, 0.035, 0.05);
            Assert.True(p.PointerHasIt);
            p.See(true, 0.051, 0.035, 0.05);
            Assert.False(p.PointerHasIt);
        }

        [Fact]
        public void AFrameAllocatesNothing()
        {
            var p = new PinchOwner();
            See(p, 0.1);
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 1000; i++)
            {
                p.PointerTook();
                See(p, i % 2 == 0 ? 0.01 : 0.1);
            }

            Assert.Equal(before, GC.GetAllocatedBytesForCurrentThread());
        }
    }
}
