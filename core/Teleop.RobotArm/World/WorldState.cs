using System;
using Teleop.RobotArm.Wire;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.World
{
    /// <summary>
    /// The headset's view of the world (docs/adr/0031 amendment 2): the newest pose of each of the scene's objects, by the time
    /// RobotHost sensed it, as world frames release from the joint link's playout, and the newest world status. A part that
    /// arrives late (older than what is held) changes nothing; an id the scene doesn't have is counted and ignored, unless RobotHost
    /// runs another scene than this one: then the ids are that one's (a scanned table, docs/adr/0041, <see cref="ScanWorldPoses"/>)
    /// and all are kept. A status that names another scene than the one before drops every pose. No clock of its own; allocates
    /// nothing after construction.
    /// </summary>
    public sealed class WorldState
    {
        private readonly bool[] _known = new bool[256];
        private readonly bool[] _posed = new bool[256];
        private readonly ObjectPose[] _pose = new ObjectPose[256];
        private readonly long[] _sensed = new long[256];
        private readonly float[] _scale = new float[256];
        private readonly byte[] _statusSha = new byte[WorldCodec.Sha256Bytes];
        private readonly byte[] _sceneSha;

        /// <param name="sceneSha256">The headset's own scene file's sha256: a status naming another scene is a mismatch.</param>
        public WorldState(WorldScene scene, ReadOnlySpan<byte> sceneSha256)
        {
            if (scene == null) throw new ArgumentNullException(nameof(scene));
            if (sceneSha256.Length != WorldCodec.Sha256Bytes) throw new ArgumentException("a 32-byte sha256", nameof(sceneSha256));
            Scene = scene;
            _sceneSha = sceneSha256.ToArray();
            foreach (SceneObject o in scene.Objects) _known[o.Id] = true;
            for (int i = 0; i < _scale.Length; i++) _scale[i] = 1f;
        }

        /// <summary>The revision of the newest sizes taken (docs/adr/0034 amendment 6); 0 before any.</summary>
        public uint SizesRevision { get; private set; }

        /// <summary>Object <paramref name="id"/>'s size factor on the scene file's size: 1 until RobotHost reports another.</summary>
        public float Scale(byte id) => _scale[id];

        /// <summary>Every object's size factor as RobotHost reports it; an id the scene doesn't have, or a factor out of range, is ignored.</summary>
        public void ApplySizes(uint revision, ReadOnlySpan<byte> ids, ReadOnlySpan<float> scales)
        {
            for (int i = 0; i < ids.Length && i < scales.Length; i++)
            {
                if (_known[ids[i]] && WorldScene.IsValidScale(scales[i])) _scale[ids[i]] = scales[i];
            }

            SizesRevision = revision;
        }

        public WorldScene Scene { get; }
        public long Superseded { get; private set; }
        public long UnknownIds { get; private set; }

        /// <summary>Counts the poses taken since the start, never reset: while it grows, world frames arrive.</summary>
        public long PosesApplied { get; private set; }

        public bool HasStatus { get; private set; }
        public WorldStatus Status { get; private set; }

        /// <summary>Whether RobotHost runs a different scene file than the headset's (known once a status has come).</summary>
        public bool SceneMismatch => HasStatus && !RunsScene(_sceneSha);

        /// <summary>Whether the newest status names the scene (or scan) file with this sha256; false before any status.</summary>
        public bool RunsScene(ReadOnlySpan<byte> sha256) => HasStatus && sha256.SequenceEqual(_statusSha);

        /// <summary>
        /// Takes one object's pose sensed at <paramref name="sensedTicks"/>; false when it is older or not the scene's. The joint
        /// port's world frame carries no flags, so a pose more than <see cref="ParkedDepth"/> below the table is taken as parked
        /// (docs/adr/0037 decision 3: <see cref="WorldScene.ParkedPose"/> is 5 m down; one knocked to the floor lands under 1 m
        /// down) and stored with <see cref="ObjectPose.FlagParked"/>.
        /// </summary>
        public bool Apply(in ObjectPose pose, long sensedTicks)
        {
            if (!_known[pose.Id] && !SceneMismatch)
            {
                UnknownIds++;
                return false;
            }

            if (_posed[pose.Id] && sensedTicks < _sensed[pose.Id])
            {
                Superseded++;
                return false;
            }

            _pose[pose.Id] = pose.Z < Scene.Table.Top - ParkedDepth
                ? new ObjectPose(pose.Id, (byte)(pose.Flags | ObjectPose.FlagParked), pose.X, pose.Y, pose.Z, pose.Qw, pose.Qx, pose.Qy, pose.Qz)
                : pose;
            _sensed[pose.Id] = sensedTicks;
            _posed[pose.Id] = true;
            PosesApplied++;
            return true;
        }

        /// <summary>How far below the table top a pose counts as parked, m.</summary>
        public const double ParkedDepth = 2.0;

        /// <summary>
        /// Takes RobotHost's status; true when it names another scene than the status before. The poses held are then another
        /// world's (its ids mean other things, and its clock may be another machine's), so they are dropped.
        /// </summary>
        public bool ApplyStatus(in WorldStatus status, ReadOnlySpan<byte> sceneSha256)
        {
            ReadOnlySpan<byte> sha = sceneSha256.Slice(0, WorldCodec.Sha256Bytes);
            bool changed = HasStatus && !RunsScene(sha);
            if (changed) Array.Clear(_posed, 0, _posed.Length);
            Status = status;
            sha.CopyTo(_statusSha);
            HasStatus = true;
            return changed;
        }

        /// <summary>The newest pose of object <paramref name="id"/>, and when it was sensed; false before its first.</summary>
        public bool TryGet(byte id, out ObjectPose pose, out long sensedTicks)
        {
            pose = _pose[id];
            sensedTicks = _sensed[id];
            return _posed[id];
        }

        public void Reset()
        {
            Array.Clear(_posed, 0, _posed.Length);
            for (int i = 0; i < _scale.Length; i++) _scale[i] = 1f;
            SizesRevision = 0;
            Superseded = UnknownIds = 0;
            HasStatus = false;
            Status = default;
        }
    }
}
