using System;
using System.Numerics;
using Teleop.Core.Types;

// C# 9: block-scoped namespace only. File-scoped namespaces (namespace X;) are C# 10
// and will not compile in Unity 2022.3.
namespace Teleop.Core.Correction
{
    /// <summary>What every corrector of this folder shares: the check of its settings, and how one pose is read from another.</summary>
    internal static class CorrectionMath
    {
        /// <summary>Things are numbered with one byte, so a table with this many places holds them all.</summary>
        internal const int IdCount = 256;

        private const float SmallestLength = 1e-4f;

        internal static void CheckConfig(in SceneCorrectorConfig config)
        {
            if (config.TicksPerSecond <= 0)
            {
                throw new ArgumentOutOfRangeException(nameof(config), config.TicksPerSecond, "TicksPerSecond must be positive.");
            }

            if (config.MaxThings <= 0 || config.MaxThings >= IdCount)
            {
                throw new ArgumentOutOfRangeException(nameof(config), config.MaxThings, "MaxThings must be 1 to 255.");
            }

            if (!(config.CommandDelaySeconds >= 0.0) || !(config.MarginSeconds >= 0.0))
            {
                throw new ArgumentOutOfRangeException(nameof(config), "The command delay and the margin must not be negative.");
            }

            if (!(Math.Abs(config.Up.Length() - 1f) < 1e-3f))
            {
                throw new ArgumentOutOfRangeException(nameof(config), "Up must be a unit vector.");
            }
        }

        /// <summary>
        /// The reported pose as the thing with the pose <paramref name="own"/> would take it over: a round thing keeps its own
        /// turn about its free axis, and a tilt below <paramref name="keepTilt"/> is left out, so that only the place and the
        /// turn about <paramref name="up"/> remain.
        /// </summary>
        internal static Pose AsSeenFrom(in Pose own, in Pose reported, Vector3 freeAxis, Vector3 up, float keepTilt)
        {
            Quaternion ownTurn = Quaternion.Normalize(own.Rotation);
            Quaternion change = freeAxis == Vector3.Zero
                ? reported.Rotation * Quaternion.Conjugate(ownTurn)
                : ShortestTurn(Vector3.Transform(freeAxis, ownTurn), Vector3.Transform(freeAxis, reported.Rotation), up);

            // Split into a turn about "up", done first, and the tilt that is left.
            float along = change.X * up.X + change.Y * up.Y + change.Z * up.Z;
            float length = MathF.Sqrt(along * along + change.W * change.W);
            if (length > SmallestLength)
            {
                // The tilt's half angle has this cosine.
                float tilt = 2f * MathF.Acos(Math.Min(length, 1f));
                if (tilt < keepTilt)
                {
                    change = new Quaternion(up * (along / length), change.W / length);
                }
            }

            return new Pose(reported.Position, Quaternion.Normalize(change * ownTurn));
        }

        /// <summary>Where a thing gets to that is fixed to another one, when that one goes from one pose to another.</summary>
        internal static Pose Along(in Pose from, in Pose to, in Pose carried)
        {
            Quaternion change = Quaternion.Normalize(to.Rotation * Quaternion.Conjugate(Quaternion.Normalize(from.Rotation)));
            return new Pose(to.Position + Vector3.Transform(carried.Position - from.Position, change),
                Quaternion.Normalize(change * carried.Rotation));
        }

        /// <summary>The smallest turn that takes one unit vector to another; end for end it goes about "up" if it can.</summary>
        private static Quaternion ShortestTurn(Vector3 from, Vector3 to, Vector3 up)
        {
            float cosine = Vector3.Dot(from, to);
            if (cosine > -1f + SmallestLength)
            {
                return Quaternion.Normalize(new Quaternion(Vector3.Cross(from, to), 1f + cosine));
            }

            Vector3 axis = up - from * Vector3.Dot(up, from);
            if (axis.Length() < SmallestLength)
            {
                axis = Vector3.Cross(from, Math.Abs(from.X) < 0.5f ? Vector3.UnitX : Vector3.UnitY);
            }

            return new Quaternion(Vector3.Normalize(axis), 0f);
        }
    }
}
