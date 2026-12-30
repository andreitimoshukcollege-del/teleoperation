#nullable enable
using System;
using System.Numerics;
using Teleop.Core.Types;
using Teleop.RobotArm.World;
using Teleop.RobotHost.ArmServer;

namespace Teleop.RobotHost.Live
{
    /// <summary>
    /// What a corrector is told about the simulated things (<see cref="CopyThing"/>), from the simulation's states and contacts:
    /// touched (by any link of the arm in the last <see cref="TouchSeconds"/>, or moved by a hand in the headset in the last <see cref="HandSeconds"/>), held (both jaws touch it),
    /// at rest (moved less than 0.5 mm and 0.3 degrees in the last <see cref="RestSeconds"/>), and what it stands on. No clock, no I/O.
    /// </summary>
    public sealed class CopyWatch
    {
        public const double TouchSeconds = 0.1;
        public const double HandSeconds = 0.3;
        public const double RestSeconds = 0.2;
        public const float RestMetres = 0.0005f;
        public const float RestRadians = 0.3f * MathF.PI / 180f;

        // The jaws in the simulation's contacts, whose links are numbered in the order of the robot's URDF (robot/isaac).
        public const byte LeftJaw = 6;
        public const byte RightJaw = 7;

        private const int Kept = 64; // states kept per thing: 0.2 s of up to 300 a second
        private readonly int[] _slots = new int[256];
        private readonly byte[] _ids;
        private readonly Vector3[] _offsets;
        private readonly ThingShapes _shapes;
        private readonly long _hand, _touch, _rest;
        private readonly byte[] _jaws, _oldJaws;
        private readonly bool[] _touching, _present, _standPresent;
        private readonly long[] _lastTouch, _lastHand;
        private readonly Vector3[] _positions, _standPositions;
        private readonly Quaternion[] _turns, _standTurns;
        private readonly int[] _standsOn;
        private readonly (long At, Vector3 Position, Quaternion Turn)[] _past;
        private readonly int[] _pastCount;
        private readonly CopyThing[] _things;
        private bool _stoodOnce;

        /// <param name="capacity">Room for this many things, the scene's own among them.</param>
        public CopyWatch(WorldScene scene, ThingShapes shapes, long ticksPerSecond, int capacity = 0)
        {
            _shapes = shapes;
            _touch = (long)(TouchSeconds * ticksPerSecond);
            _hand = (long)(HandSeconds * ticksPerSecond);
            _rest = (long)(RestSeconds * ticksPerSecond);
            Count = scene.Objects.Length;
            int n = Math.Max(Count, capacity);
            Array.Fill(_slots, -1);
            _ids = new byte[n];
            _offsets = new Vector3[n];
            for (int i = 0; i < Count; i++)
            {
                _ids[i] = scene.Objects[i].Id;
                _slots[_ids[i]] = i;
            }

            _jaws = new byte[n];
            _oldJaws = new byte[n];
            _touching = new bool[n];
            _present = new bool[n];
            _standPresent = new bool[n];
            _lastTouch = new long[n];
            _lastHand = new long[n];
            Array.Fill(_lastTouch, long.MinValue);
            Array.Fill(_lastHand, long.MinValue);
            _positions = new Vector3[n];
            _standPositions = new Vector3[n];
            _turns = new Quaternion[n];
            _standTurns = new Quaternion[n];
            _standsOn = new int[n];
            _past = new (long, Vector3, Quaternion)[n * Kept];
            _pastCount = new int[n];
            _things = new CopyThing[n];
        }

        /// <summary>The things watched: the scene's own, then the added ones in the order they came.</summary>
        public int Count { get; private set; }

        /// <summary>The thing's place among them, or -1.</summary>
        public int SlotOf(byte id) => _slots[id];

        public byte IdAt(int slot) => _ids[slot];

        /// <summary>
        /// A thing the simulation got beside the scan's, or its new shape. <paramref name="offset"/>: its body's middle from the point the
        /// live scan's poses speak of, in its own frame; <see cref="See"/> gives the pose of that point.
        /// </summary>
        public void Set(byte id, Vector3[][] pieces, Vector3 offset)
        {
            if (_slots[id] < 0)
            {
                _slots[id] = Count;
                _ids[Count++] = id;
            }

            _offsets[_slots[id]] = offset;
            _shapes.Set(_slots[id], pieces);
            _stoodOnce = false;
        }

        /// <summary>All the arm's contacts at that moment. The simulation says so when they change, with none when the last one ends.</summary>
        public void OnContacts(long sensed, ReadOnlySpan<ArmServerContact> contacts)
        {
            for (int i = 0; i < _touching.Length; i++)
            {
                if (_touching[i]) _lastTouch[i] = sensed; // until now, if it is not named again
                _touching[i] = false;
                _jaws[i] = 0;
            }

            foreach (ArmServerContact c in contacts)
            {
                int i = _slots[c.Object];
                if (i < 0) continue;
                _touching[i] = true;
                _lastTouch[i] = sensed;
                if (c.Link == LeftJaw) _jaws[i] |= 1;
                if (c.Link == RightJaw) _jaws[i] |= 2;
            }
        }

        /// <summary>A hand in the headset moved it, or asked to.</summary>
        public void OnHand(int index, long now) => _lastHand[index] = now;

        /// <summary>The table was put back to the scan: nothing before counts.</summary>
        public void Reset() => Array.Clear(_pastCount, 0, _pastCount.Length);

        /// <summary>The things of one state, in the scene's order.</summary>
        public ReadOnlySpan<CopyThing> See(long sensed, ReadOnlySpan<ObjectPose> state)
        {
            int count = 0;
            foreach (ref readonly ObjectPose p in state)
            {
                int i = _slots[p.Id];
                if (i < 0) continue;
                _positions[i] = new Vector3(p.X, p.Y, p.Z);
                _turns[i] = new Quaternion(p.Qx, p.Qy, p.Qz, p.Qw);
                _present[i] = !p.Parked;
            }

            FindSupports();
            foreach (ref readonly ObjectPose p in state)
            {
                int i = _slots[p.Id];
                if (i < 0 || count == _things.Length) continue;
                bool touched = _touching[i] || (_lastTouch[i] != long.MinValue && sensed - _lastTouch[i] < _touch) ||
                    (_lastHand[i] != long.MinValue && sensed - _lastHand[i] < _hand); // not held: a grasp that failed is let go of, a hand's never
                bool held = _jaws[i] == 3;
                byte on = _present[i] && _standsOn[i] >= 0 ? _ids[_standsOn[i]] : (byte)0;
                _things[count++] = new CopyThing(p.Id, new Pose(_positions[i] - Vector3.Transform(_offsets[i], _turns[i]), _turns[i]), _present[i], touched, held, AtRest(i, sensed), on);
            }

            return _things.AsSpan(0, count);
        }

        private bool AtRest(int i, long sensed)
        {
            Span<(long At, Vector3 Position, Quaternion Turn)> past = _past.AsSpan(i * Kept, Kept);
            past[_pastCount[i] % Kept] = (sensed, _positions[i], _turns[i]);
            int n = ++_pastCount[i];
            for (int back = 1; back < Math.Min(n, Kept); back++)
            {
                var old = past[(n - 1 - back) % Kept];
                if (Moved(old.Position, old.Turn, _positions[i], _turns[i])) return false;
                if (sensed - old.At >= _rest) return true;
            }

            return false; // not yet watched for so long
        }

        private void FindSupports()
        {
            bool moved = !_stoodOnce;
            for (int i = 0; i < Count && !moved; i++)
            {
                moved = _present[i] != _standPresent[i] || Moved(_standPositions[i], _standTurns[i], _positions[i], _turns[i]);
            }

            if (!moved) return;
            _stoodOnce = true;
            _present.CopyTo(_standPresent, 0);
            _positions.CopyTo(_standPositions, 0);
            _turns.CopyTo(_standTurns, 0);
            _shapes.FindSupports(_positions, _turns, _present, _standsOn);
        }

        internal static bool Moved(Vector3 a, Quaternion qa, Vector3 b, Quaternion qb) =>
            Vector3.Distance(a, b) >= RestMetres || Angle(qa, qb) >= RestRadians;

        // From the turn between the two, not from their dot product, which cannot tell such small angles in floats.
        internal static float Angle(Quaternion a, Quaternion b)
        {
            Quaternion d = Quaternion.Conjugate(a) * b;
            return 2 * MathF.Atan2(new Vector3(d.X, d.Y, d.Z).Length(), MathF.Abs(d.W));
        }
    }
}
