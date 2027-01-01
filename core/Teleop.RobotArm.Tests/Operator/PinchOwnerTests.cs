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

        private static void Point(PinchOwner p, double distance, bool active = true, bool tracked = true) => p.Point(active, tracked, distance, 0.02, PointerRelease);

        private static void Is(PinchOwner p, bool pinched, bool rising) => Assert.Equal((pinched, rising), (p.Pinched, p.Rising));

        [Fact]
        public void AnOrdinaryPinchRisesOnceAndClicks()
        {
            var p = new PinchOwner();
            Point(p, 0.1);
            Is(p, false, false);
            Point(p, 0.021);
            Is(p, false, false);
            Point(p, 0.019);
            Is(p, true, true);
            Assert.True(p.MayClick);
            Point(p, 0.034);
            Is(p, true, false);
            Point(p, 0.035);
            Is(p, false, false);
            Point(p, 0.01);
            Is(p, true, true);
            Assert.True(p.MayClick);
        }

        // One hand drives the robot, the other presses PAUSE: the pointer wakes up with the first hand still closed.
        [Fact]
        public void APinchHeldWhileThePointerWakesUpCountsForNothingUntilTheHandWasOpen()
        {
            var p = new PinchOwner();
            Point(p, 0.1);
            for (int i = 0; i < 10; i++) Point(p, 0.01, active: false);
            for (int i = 0; i < 100; i++)
            {
                Point(p, i % 10 == 0 ? 0.034 : 0.01, tracked: i % 25 != 7); // loosened but not open, and lost now and then
                Is(p, false, false);
                Assert.False(p.MayClick);
            }

            Point(p, 0.2, tracked: false); // not seen open
            Point(p, double.NaN);
            Point(p, 0.01);
            Is(p, false, false);
            Point(p, 0.035);
            Is(p, false, false);
            Point(p, 0.01);
            Is(p, true, true);
            Assert.True(p.MayClick);
        }

        [Fact]
        public void AHandThatWasOpenWhileThePointerSleptMustBeSeenOpenAgain()
        {
            var p = new PinchOwner();
            Point(p, 0.1, active: false);
            Point(p, 0.01);
            Is(p, false, false);
            Assert.False(p.MayClick);
        }

        // The pointer takes such a pinch from the clutch when its ray is on something, as it does any other.
        [Fact]
        public void APinchThatCountsForNothingIsStillSeenToClose()
        {
            var p = new PinchOwner();
            Point(p, 0.01, active: false);
            Assert.False(p.Closing);
            Point(p, 0.01);
            Assert.True(p.Closing);
            Point(p, 0.01);
            Assert.False(p.Closing);
        }

        [Fact]
        public void AClosedHandBackFromLostTrackingTakesThingsButClicksNothing()
        {
            var p = new PinchOwner();
            Point(p, 0.1);
            Point(p, 0.01);
            Point(p, 0.01, tracked: false);
            Is(p, false, false);
            Point(p, 0.01);
            Is(p, true, true);
            Assert.False(p.MayClick);
            Point(p, 0.1);
            Point(p, 0.01);
            Is(p, true, true);
            Assert.True(p.MayClick);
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
                Point(p, i % 2 == 0 ? 0.01 : 0.1, active: i % 7 != 0);
            }

            Assert.Equal(before, GC.GetAllocatedBytesForCurrentThread());
        }
    }
}
