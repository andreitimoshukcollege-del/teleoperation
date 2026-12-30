using System;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.World;
using Xunit;

namespace Teleop.RobotArm.Tests.World
{
    /// <summary>Dragging the scene's objects with a pointing ray while the robot is off (docs/adr/0031 amendment 5).</summary>
    public sealed class PointerDragTests
    {
        // The shipped scene: post-left (1) at (0.50, 0.30), post-right (2) at (0.50, -0.30), wall (3) at (0.62, 0), can (4) at
        // (0.40, 0); the table's top at z = 0; the placement region x 0.28-0.85, y +-0.65. The operator's eye about (-0.5, 0, 0.6).
        private const double Ex = -0.5, Ey = 0.0, Ez = 0.6;

        private static WorldState Posed(WorldScene scene)
        {
            var world = new WorldState(scene, new byte[32]);
            foreach (SceneObject o in scene.Objects) world.Apply(ObjectPose.Of(o.Id, 0, o.Nominal), 1);
            return world;
        }

        /// <summary>A ray from the eye at the point (x, y, z).</summary>
        private static void At(PointerDrag d, int hand, bool pinch, double x, double y, double z, WorldState world, bool tracked = true) =>
            d.Update(hand, tracked, pinch, Ex, Ey, Ez, x - Ex, y - Ey, z - Ez, world);

        [Fact]
        public void APinchOnAnObject_DragsItAlongTheTable_AndReleasingAsksOnce()
        {
            WorldScene scene = SceneDocumentTests.LoadShipped();
            WorldState world = Posed(scene);
            var d = new PointerDrag(scene);
            At(d, 1, true, 0.40, 0.0, 0.10, world); // the can's centre
            Assert.True(d.IsDragging);
            Assert.Equal((byte)4, d.DraggedId);
            At(d, 1, true, 0.40, 0.10, 0.10, world);
            At(d, 1, true, 0.40, 0.20, 0.10, world);
            RigidTransform preview = d.Preview;
            Assert.Equal(0.20, preview.Y, 2); // on the level through its centre, the ray moved 0.2 m across
            Assert.Equal(0.40, preview.X, 2);
            Assert.Equal(0.10, preview.Z, 6); // stood on the table
            Assert.False(d.TryTakeRequest(out _));
            At(d, 1, false, 0.40, 0.20, 0.10, world);
            Assert.False(d.IsDragging);
            Assert.True(d.TryTakeRequest(out ObjectPose move));
            Assert.Equal(((byte)4, 0.20f), (move.Id, (float)Math.Round(move.Y, 2)));
            Assert.False(d.TryTakeRequest(out _));
        }

        [Fact]
        public void TheNearestObjectAlongTheRay_IsTaken_AndMissingAsksNothing()
        {
            WorldScene scene = SceneDocumentTests.LoadShipped();
            WorldState world = Posed(scene);
            var d = new PointerDrag(scene);
            // From the eye through the can at (0.40, 0) and on to the wall at (0.62, 0): the can is nearer.
            Assert.Equal(3, d.Hit(Ex, Ey, Ez, 0.40 - Ex, 0 - Ey, 0.10 - Ez, world, out double near));
            Assert.True(near > 0.8 && near < 1.2);
            Assert.Equal(-1, d.Hit(Ex, Ey, Ez, 0.40 - Ex, 0.5 - Ey, 0.0 - Ez, world, out _)); // the bare table
            At(d, 0, true, 0.30, 0.6, 0.0, world);
            Assert.False(d.IsDragging);
            At(d, 0, false, 0.30, 0.6, 0.0, world);
            Assert.False(d.TryTakeRequest(out _));
        }

        [Fact]
        public void TheDrag_StaysOnTheTable_AndAClickWithoutMovingAsksNothing()
        {
            WorldScene scene = SceneDocumentTests.LoadShipped();
            WorldState world = Posed(scene);
            var d = new PointerDrag(scene);
            At(d, 0, true, 0.50, 0.30, 0.25, world);
            Assert.Equal((byte)1, d.DraggedId);
            At(d, 0, true, 0.50, 3.0, 0.25, world); // far off the side
            Assert.True(d.Preview.Y <= scene.RegionYMax - scene.Objects[0].FootprintRadius + 1e-9);
            At(d, 0, true, 0.50, 0.30, 0.25, world); // back where it was
            At(d, 0, false, 0.50, 0.30, 0.25, world);
            Assert.False(d.TryTakeRequest(out _));
        }

        [Fact]
        public void AFallenObject_IsStoodUpByAClick_EvenOffTheTable()
        {
            WorldScene scene = SceneDocumentTests.LoadShipped();
            WorldState world = Posed(scene);
            // The can on the floor beyond the table's far edge, lying on its side.
            RigidTransform lying = new RigidTransform(1.05, 0.1, -0.81, 1, 0, 0, 0).Compose(RigidTransform.Rotation(1, 0, 0, Math.PI / 2));
            world.Apply(ObjectPose.Of(4, 0, lying), 2);
            var d = new PointerDrag(scene);
            At(d, 0, true, 1.05, 0.1, -0.81, world);
            Assert.Equal((byte)4, d.DraggedId);
            At(d, 0, false, 1.05, 0.1, -0.81, world);
            Assert.True(d.TryTakeRequest(out ObjectPose move), "a click on a fallen object asks to stand it up");
            Assert.True(scene.FitsOnTable(3, move.X, move.Y), $"stood at ({move.X}, {move.Y})");
            Assert.Equal(0.10, move.Z, 5);
        }

        [Fact]
        public void OneObjectAtATime_AndLostTrackingCancels()
        {
            WorldScene scene = SceneDocumentTests.LoadShipped();
            WorldState world = Posed(scene);
            var d = new PointerDrag(scene);
            At(d, 0, true, 0.50, 0.30, 0.25, world);
            At(d, 1, true, 0.50, -0.30, 0.25, world); // the other hand cannot take another meanwhile
            Assert.Equal(0, d.Owner);
            At(d, 0, true, 0.50, 0.10, 0.25, world, tracked: false);
            Assert.False(d.IsDragging);
            At(d, 0, false, 0.50, 0.10, 0.25, world);
            Assert.False(d.TryTakeRequest(out _));
        }

        [Fact]
        public void Dragging_AllocatesNothing()
        {
            WorldScene scene = SceneDocumentTests.LoadShipped();
            WorldState world = Posed(scene);
            var d = new PointerDrag(scene);
            At(d, 0, true, 0.40, 0.0, 0.10, world);
            int i = 0;
            Teleop.Core.Tests.TestSupport.AllocationAssert.Zero(() =>
            {
                At(d, 0, true, 0.40, 0.001 * (i % 100), 0.10, world);
                At(d, 1, false, 0.7, 0.4, 0.0, world);
                i++;
            }, iterations: 1000);
        }

        [Fact]
        public void AResizedObject_IsHitByItsSize_AndStandsOnTheTableAtIt()
        {
            WorldScene scene = SceneDocumentTests.LoadShipped();
            WorldState world = Posed(scene);
            world.ApplySizes(1, new byte[] { 4 }, new[] { 1.953125f });
            // The can at 1.25^3 stands 0.39 m tall: its centre at 0.195 once moved there. A ray 0.18 m above its old centre still hits it.
            world.Apply(new ObjectPose(4, 0, 0.40f, 0f, 0.195f, 1, 0, 0, 0), 2);
            var d = new PointerDrag(scene);
            At(d, 1, true, 0.40, 0.0, 0.28, world);
            Assert.True(d.IsDragging);
            At(d, 1, true, 0.40, 0.10, 0.28, world);
            Assert.Equal(0.1953125, d.Preview.Z, 5);
        }

        // --- a scanned table (docs/adr/0041 decision 5) -----------------------------------------------------------------------

        // A flat book (3), a small toy (5) close beside it, and the table x 0 to 1, y -0.6 to 0.6.
        private static readonly WorldScene Scanned = WorldScene.OfScan("t", "jetrover", new[]
        {
            new ScannedThing(3, "book", 0.40, 0.00, -0.15, 0.30, 0.20, 0.03, 1),
            new ScannedThing(5, "toy", 0.40, 0.14, -0.14, 0.04, 0.04, 0.06, 1),
        });

        private static PointerDrag OverTheTable()
        {
            var d = new PointerDrag(Scanned, 0, 1, -0.6, 0.6);
            for (int hand = 0; hand < PointerDrag.Hands; hand++) d.Update(hand, true, false, Ex, Ey, Ez, 0, 0, 1, Posed(Scanned));
            return d;
        }

        private static ObjectPose Turned(byte id, double x, double y, double z, RigidTransform turn) =>
            ObjectPose.Of(id, 0, new RigidTransform(x, y, z, turn.Qw, turn.Qx, turn.Qy, turn.Qz));

        [Fact]
        public void AScannedThing_FollowsTheRay_AtItsOwnHeightAndYaw_AndIsAskedForOnce()
        {
            WorldState world = Posed(Scanned);
            world.Apply(Turned(5, 0.40, 0.14, -0.10, RigidTransform.Rotation(0, 0, 1, 0.7)), 2); // on something: higher than scanned
            PointerDrag d = OverTheTable();
            At(d, 0, true, 0.40, 0.14, -0.10, world);
            Assert.Equal((byte)5, d.DraggedId);
            At(d, 0, true, 0.55, -0.16, -0.10, world);
            RigidTransform p = d.Preview, turn = RigidTransform.Rotation(0, 0, 1, 0.7);
            Assert.Equal((0.55, -0.16, -0.10), (Math.Round(p.X, 5), Math.Round(p.Y, 5), Math.Round(p.Z, 5)));
            Assert.Equal((turn.Qw, turn.Qz), (p.Qw, p.Qz), new Near(1e-6));
            Assert.Equal((0.0, 0.0), (p.Qx, p.Qy));
            At(d, 0, false, 0.55, -0.16, -0.10, world);
            Assert.True(d.TryTakeRequest(out ObjectPose move));
            Assert.Equal((5, 0.55, -0.16, -0.10), (move.Id, Math.Round(move.X, 5), Math.Round(move.Y, 5), Math.Round(move.Z, 5)));
            Assert.False(d.IsDragging || d.TryTakeRequest(out _));
        }

        private sealed class Near : System.Collections.Generic.IEqualityComparer<(double, double)>
        {
            private readonly double _within;
            public Near(double within) => _within = within;
            public bool Equals((double, double) a, (double, double) b) => Math.Abs(a.Item1 - b.Item1) < _within && Math.Abs(a.Item2 - b.Item2) < _within;
            public int GetHashCode((double, double) v) => 0;
        }

        [Fact]
        public void AScannedThing_IsHitByItsOwnBox_TurnedAsItLies()
        {
            WorldState world = Posed(Scanned);
            PointerDrag d = OverTheTable();
            int Hit(double x, double y, double z) => d.Hit(Ex, Ey, Ez, x - Ex, y - Ey, z - Ez, world, out _);
            Assert.Equal(1, Hit(0.40, 0.14, -0.14)); // the toy, which the book's sphere would cover
            Assert.Equal(0, Hit(0.40, 0.00, -0.15));
            Assert.Equal(-1, Hit(0.40, 0.14, -0.05)); // over the toy
            Assert.Equal(-1, Hit(0.40, -0.13, -0.165)); // the bare table beside the book
            world.Apply(Turned(3, 0.40, 0.00, -0.15, RigidTransform.Rotation(0, 0, 1, Math.PI / 2)), 2);
            Assert.Equal(0, Hit(0.40, -0.13, -0.165)); // turned, it reaches there
        }

        [Fact]
        public void AScannedThing_StaysOverTheTable_AndAClickAsksNothing()
        {
            WorldState world = Posed(Scanned);
            PointerDrag d = OverTheTable();
            At(d, 0, true, 0.40, 0.14, -0.14, world);
            At(d, 0, true, 0.40, 3.0, -0.14, world);
            Assert.Equal(0.6, d.Preview.Y, 9); // its middle over the edge, no more
            At(d, 0, true, 9.0, 0.0, -0.14, world);
            Assert.Equal(1.0, d.Preview.X, 9);
            At(d, 0, true, 0.40, 0.14, -0.14, world);
            At(d, 0, false, 0.40, 0.14, -0.14, world);
            Assert.False(d.TryTakeRequest(out _));
        }

        [Fact]
        public void AFallenScannedThing_IsStoodUpByAClick()
        {
            WorldState world = Posed(Scanned);
            world.Apply(Turned(5, 0.40, 0.20, -0.15, RigidTransform.Rotation(0, 0, 1, 0.5).Compose(RigidTransform.Rotation(1, 0, 0, Math.PI / 2))), 2);
            PointerDrag d = OverTheTable();
            At(d, 0, true, 0.40, 0.20, -0.15, world);
            At(d, 0, false, 0.40, 0.20, -0.15, world);
            Assert.True(d.TryTakeRequest(out ObjectPose move));
            Assert.Equal((0f, 0f), (move.Qx, move.Qy));
            Assert.Equal(-0.15, move.Z, 6);
        }

        [Fact]
        public void APinchHeldSinceBefore_TakesNoScannedThing_AndTheBenchsSizesDoNotCount()
        {
            WorldState world = Posed(Scanned);
            world.ApplySizes(1, new byte[] { 5 }, new[] { 1.953125f });
            var d = new PointerDrag(Scanned, 0, 1, -0.6, 0.6);
            At(d, 0, true, 0.40, 0.14, -0.14, world);
            Assert.False(d.IsDragging);
            At(d, 0, false, 0.40, 0.14, -0.14, world);
            Assert.Equal(-1, d.Hit(Ex, Ey, Ez, 0.40 - Ex, 0.14 - Ey, -0.083 - Ez, world, out _)); // over it as scanned, in it at 1.95 times
            At(d, 0, true, 0.40, 0.14, -0.14, world);
            Assert.True(d.IsDragging);
        }

        [Fact]
        public void DraggingAScannedThing_AllocatesNothing()
        {
            WorldState world = Posed(Scanned);
            PointerDrag d = OverTheTable();
            At(d, 0, true, 0.40, 0.14, -0.14, world);
            Assert.True(d.IsDragging);
            int i = 0;
            double sum = 0;
            Teleop.Core.Tests.TestSupport.AllocationAssert.Zero(() =>
            {
                At(d, 0, true, 0.40, 0.001 * (i++ % 100), -0.14, world);
                At(d, 1, false, 0.7, 0.4, 0.0, world);
                sum += d.Preview.X + d.Hit(Ex, Ey, Ez, 0.9, 0, -0.75, world, out _);
            }, iterations: 1000);
        }
    }
}
