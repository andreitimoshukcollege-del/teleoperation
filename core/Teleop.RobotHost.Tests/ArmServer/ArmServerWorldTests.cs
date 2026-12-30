using System;
using Teleop.RobotArm.World;
using Teleop.RobotHost.ArmServer;

namespace Teleop.RobotHost.Tests.ArmServer
{
    /// <summary>The arm-server wire's world kinds (docs/adr/0031 amendment 2): round trips, and what is refused.</summary>
    public class ArmServerWorldTests
    {
        private readonly byte[] _buffer = new byte[ArmServerWire.MaxBytes];

        private static ObjectPose Pose(byte id, float x) => new ObjectPose(id, ObjectPose.FlagKinematic, x, -0.25f, 0.15f, 0.5f, 0.5f, -0.5f, 0.5f);

        [Fact]
        public void EveryWorldKind_RoundTrips()
        {
            byte[] sha = new byte[32];
            sha[0] = 9;
            Assert.True(ArmServerWorld.TryEncodeWorldInfo(1, sha, new byte[] { 1, 2, 3 }, _buffer, out int n));
            Assert.Equal(ArmServerWorld.KindWorldInfo, ArmServerWire.KindOf(_buffer.AsSpan(0, n)));
            Assert.True(ArmServerWorld.TryDecodeWorldInfo(_buffer.AsSpan(0, n), out ReadOnlySpan<byte> gotSha, out ReadOnlySpan<byte> ids));
            Assert.Equal(9, gotSha[0]);
            Assert.Equal(new byte[] { 1, 2, 3 }, ids.ToArray());

            var objects = new ObjectPose[ArmServerWorld.MaxObjectsPerWorld];
            for (int i = 0; i < objects.Length; i++) objects[i] = Pose((byte)(i + 1), 0.01f * i);
            Assert.True(ArmServerWorld.TryEncodeWorld(2, 77, 5, 6, 1, 2, objects, _buffer, out n));
            Assert.True(n <= ArmServerWire.MaxBytes);
            var back = new ObjectPose[ArmServerWorld.MaxObjectsPerWorld];
            Assert.True(ArmServerWorld.TryDecodeWorld(_buffer.AsSpan(0, n), out long sensed, out uint snap, out uint rev, out byte part, out byte parts, back, out int count));
            Assert.Equal((77L, 5u, 6u, (byte)1, (byte)2, 16), (sensed, snap, rev, part, parts, count));
            Assert.Equal(objects[15].ToString(), back[15].ToString());
            Assert.Equal(ObjectPose.FlagKinematic, back[3].Flags);

            Assert.True(ArmServerWorld.TryEncodePlace(3, 88, 12, PlaceCause.Layout, Pose(4, 0.5f), _buffer, out n));
            Assert.True(ArmServerWorld.TryDecodePlace(_buffer.AsSpan(0, n), out long host, out uint request, out PlaceCause cause, out ObjectPose placed));
            Assert.Equal((88L, 12u, PlaceCause.Layout, (byte)4, 0.5f), (host, request, cause, placed.Id, placed.X));

            Assert.True(ArmServerWorld.TryEncodePlaced(4, 12, PlaceOutcome.Applied, 9, Pose(4, 0.5f), _buffer, out n));
            Assert.True(ArmServerWorld.TryDecodePlaced(_buffer.AsSpan(0, n), out request, out PlaceOutcome outcome, out rev, out placed));
            Assert.Equal((12u, PlaceOutcome.Applied, 9u, (byte)4), (request, outcome, rev, placed.Id));

            var contacts = new[] { new ArmServerContact(1, 254, 3, 7.5f) };
            Assert.True(ArmServerWorld.TryEncodeContacts(5, 99, contacts, _buffer, out n));
            var cback = new ArmServerContact[4];
            Assert.True(ArmServerWorld.TryDecodeContacts(_buffer.AsSpan(0, n), out sensed, cback, out count));
            Assert.Equal((99L, 1, (byte)254, 7.5f), (sensed, count, cback[0].Link, cback[0].ForceNewtons));
        }

        [Fact]
        public void BadWorldDatagrams_AreRefused()
        {
            var objects = new[] { Pose(1, 0.5f) };
            Assert.False(ArmServerWorld.TryEncodeWorld(1, 0, 0, 0, 2, 2, objects, _buffer, out _)); // part >= parts
            Assert.False(ArmServerWorld.TryEncodeWorld(1, 0, 0, 0, 0, 1, new ObjectPose[ArmServerWorld.MaxObjectsPerWorld + 1], _buffer, out _));
            Assert.True(ArmServerWorld.TryEncodeWorld(1, 0, 0, 0, 0, 1, objects, _buffer, out int n));
            var back = new ObjectPose[4];
            Assert.False(ArmServerWorld.TryDecodeWorld(_buffer.AsSpan(0, n - 1), out _, out _, out _, out _, out _, back, out _));
            Assert.False(ArmServerWorld.TryDecodePlace(_buffer.AsSpan(0, n), out _, out _, out _, out _)); // another kind
            Assert.True(ArmServerWorld.TryEncodePlace(1, 0, 1, PlaceCause.Reset, objects[0], _buffer, out n));
            _buffer[8 + 12] = 4; // no such cause
            Assert.False(ArmServerWorld.TryDecodePlace(_buffer.AsSpan(0, n), out _, out _, out _, out _));
            Assert.False(ArmServerWorld.TryEncodeWorldInfo(1, new byte[31], new byte[1], _buffer, out _));
        }

        [Fact]
        public void ACorrection_RoundTripsWhole_AndIsRefusedOtherwise()
        {
            var entries = new CorrectEntry[ArmServerWorld.MaxCorrections];
            for (int i = 0; i < entries.Length; i++) entries[i] = new CorrectEntry((PlaceCause)(6 + i % 3), Pose((byte)(i + 1), 0.01f * i));
            Assert.True(ArmServerWorld.TryEncodeCorrect(1, 88, 12, entries, _buffer, out int n));
            var back = new CorrectEntry[ArmServerWorld.MaxCorrections];
            Assert.True(ArmServerWorld.TryDecodeCorrect(_buffer.AsSpan(0, n), out long host, out uint request, back, out int count));
            Assert.Equal((88L, 12u, 16), (host, request, count));
            Assert.Equal((PlaceCause.BringBack, (byte)3, 0.02f), (back[2].Cause, back[2].Pose.Id, back[2].Pose.X));
            Assert.False(ArmServerWorld.TryDecodeCorrect(_buffer.AsSpan(0, n - 1), out _, out _, back, out _));
            Assert.False(ArmServerWorld.TryDecodeCorrect(_buffer.AsSpan(0, n), out _, out _, new CorrectEntry[15], out _));
            _buffer[8 + 13] = (byte)PlaceCause.Headset;
            Assert.False(ArmServerWorld.TryDecodeCorrect(_buffer.AsSpan(0, n), out _, out _, back, out _));
            Assert.False(ArmServerWorld.TryEncodeCorrect(1, 88, 12, ReadOnlySpan<CorrectEntry>.Empty, _buffer, out _));
            Assert.False(ArmServerWorld.TryEncodeCorrect(1, 88, 12, new[] { new CorrectEntry(PlaceCause.Park, Pose(1, 0)) }, _buffer, out _));

            var stands = new ObjectPose[ArmServerWorld.MaxCorrections];
            for (int i = 0; i < stands.Length; i++) stands[i] = entries[i].Pose;
            Assert.True(ArmServerWorld.TryEncodeCorrected(2, 12, PlaceOutcome.NothingUnder, 3, 9, stands, _buffer, out n));
            var got = new ObjectPose[ArmServerWorld.MaxCorrections];
            Assert.True(ArmServerWorld.TryDecodeCorrected(_buffer.AsSpan(0, n), out request, out PlaceOutcome outcome, out byte thing, out uint revision, got, out count));
            Assert.Equal((12u, PlaceOutcome.NothingUnder, (byte)3, 9u, 16), (request, outcome, thing, revision, count));
            Assert.Equal((stands[15].Id, stands[15].X), (got[15].Id, got[15].X));
            Assert.False(ArmServerWorld.TryDecodeCorrected(_buffer.AsSpan(0, n - 1), out _, out _, out _, out _, got, out _));
            _buffer[8 + 4] = 12; // no such outcome
            Assert.False(ArmServerWorld.TryDecodeCorrected(_buffer.AsSpan(0, n), out _, out _, out _, out _, got, out _));
        }

        [Fact]
        public void APoseIsValid_OnlyFiniteWithAUnitQuaternion()
        {
            Assert.True(new ObjectPose(1, 0, 0.5f, 0, 0.1f, 1, 0, 0, 0).IsValid());
            Assert.False(new ObjectPose(1, 0, float.NaN, 0, 0.1f, 1, 0, 0, 0).IsValid());
            Assert.False(new ObjectPose(1, 0, 0.5f, 0, 0.1f, 0.5f, 0, 0, 0).IsValid());
        }
    }
}
