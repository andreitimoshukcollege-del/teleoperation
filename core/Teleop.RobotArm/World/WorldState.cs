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
        private readonly uint[] _snapshot = new uint[256];

        // The corrections heard (0x94), by id: how many, and of the last few what each was and from which frame it holds.
        private readonly byte[] _counter = new byte[256];
        private readonly int[] _corrections = new int[256];
        private readonly byte[] _kinds = new byte[256 * CorrectionsKept];
        private readonly uint[] _froms = new uint[256 * CorrectionsKept];
        private bool _correctionsHeard;

        // The extra parts heard (0x97), by id - MinId.
        private readonly ExtraPart[] _extras = new ExtraPart[ExtraPartsCodec.MaxId - ExtraPartsCodec.MinId + 1];
        private readonly bool[] _extraHeard = new bool[ExtraPartsCodec.MaxId - ExtraPartsCodec.MinId + 1];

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
        /// <paramref name="snapshot"/> is the number of the world frame it came in (<see cref="WorldCorrectionCodec"/> counts by it).
        /// </summary>
        public bool Apply(in ObjectPose pose, long sensedTicks, uint snapshot = 0)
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

            _pose[pose.Id] = FromFrame(pose, Scene.Table.Top);
            _sensed[pose.Id] = sensedTicks;
            _snapshot[pose.Id] = snapshot;
            _posed[pose.Id] = true;
            PosesApplied++;
            return true;
        }

        /// <summary>How far below the table top a pose counts as parked, m.</summary>
        public const double ParkedDepth = 2.0;

        /// <summary>A pose as the headset takes it from a world frame: parked when it lies more than <see cref="ParkedDepth"/> below the table top.</summary>
        public static ObjectPose FromFrame(in ObjectPose pose, double tableTop) => pose.Z < tableTop - ParkedDepth
            ? new ObjectPose(pose.Id, (byte)(pose.Flags | ObjectPose.FlagParked), pose.X, pose.Y, pose.Z, pose.Qw, pose.Qx, pose.Qy, pose.Qz)
            : pose;

        /// <summary>
        /// The other way round: a pose as a host puts it into a world frame. A thing that is out of the simulation where it stood (the live
        /// scan took it away, docs/adr/0041 section 11) keeps its pose and only carries the flag; the frame would lose it, and the headset
        /// would go on drawing the thing. So it goes down to <see cref="WorldScene.ParkZ"/>, where the other parked ones are.
        /// </summary>
        public static ObjectPose ForFrame(in ObjectPose pose, double tableTop) => pose.Parked && !(pose.Z < tableTop - ParkedDepth)
            ? new ObjectPose(pose.Id, pose.Flags, pose.X, pose.Y, (float)WorldScene.ParkZ, pose.Qw, pose.Qx, pose.Qy, pose.Qz)
            : pose;

        /// <summary>
        /// Takes RobotHost's status; true when it names another scene than the status before. The poses held are then another
        /// world's (its ids mean other things, and its clock may be another machine's), so they are dropped.
        /// </summary>
        public bool ApplyStatus(in WorldStatus status, ReadOnlySpan<byte> sceneSha256)
        {
            ReadOnlySpan<byte> sha = sceneSha256.Slice(0, WorldCodec.Sha256Bytes);
            bool changed = HasStatus && !RunsScene(sha);
            if (changed)
            {
                Array.Clear(_posed, 0, _posed.Length);
                ForgetScan();
            }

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

        /// <summary>The number of the world frame <see cref="TryGet"/>'s pose came in; it means nothing before the first.</summary>
        public uint SnapshotOf(byte id) => _snapshot[id];

        /// <summary>How many of a thing's last corrections are kept, for a frame that is still waiting out the playout.</summary>
        public const int CorrectionsKept = 4;

        /// <summary>
        /// Takes a 0x94: every thing with how often it has been corrected so far, holding from world frame
        /// <paramref name="fromFrame"/> on. A thing whose count has changed was corrected; the first message heard only says where
        /// the counts stand, and so does one from a RobotHost that has started again (frame 0, count 0).
        /// </summary>
        public void ApplyCorrections(uint fromFrame, ReadOnlySpan<WorldCorrection> things)
        {
            foreach (WorldCorrection c in things)
            {
                if (_correctionsHeard && c.Counter != _counter[c.Id] && !(fromFrame == 0 && c.Counter == 0))
                {
                    int at = c.Id * CorrectionsKept + _corrections[c.Id] % CorrectionsKept;
                    _kinds[at] = c.Kind;
                    _froms[at] = fromFrame;
                    _corrections[c.Id]++;
                }

                _counter[c.Id] = c.Counter;
            }

            _correctionsHeard = true;
        }

        /// <summary>How many corrections of <paramref name="id"/> have been heard since the scene was named.</summary>
        public int Corrections(byte id) => _corrections[id];

        /// <summary>Correction <paramref name="number"/> of <paramref name="id"/>, from 0: one of the last <see cref="CorrectionsKept"/>.</summary>
        public void GetCorrection(byte id, int number, out byte kind, out uint fromFrame)
        {
            int at = id * CorrectionsKept + number % CorrectionsKept;
            kind = _kinds[at];
            fromFrame = _froms[at];
        }

        /// <summary>
        /// Takes a 0x97. The parts are merged by id: one that a message doesn't list stays as it is, because more than
        /// <see cref="ExtraPartsCodec.MaxParts"/> come in several messages. A part goes when an entry says it isn't there.
        /// </summary>
        public void ApplyExtraParts(ReadOnlySpan<ExtraPart> parts)
        {
            foreach (ExtraPart part in parts)
            {
                _extras[part.Id - ExtraPartsCodec.MinId] = part;
                _extraHeard[part.Id - ExtraPartsCodec.MinId] = true;
            }
        }

        /// <summary>What RobotHost last said about the extra part <paramref name="id"/>; false when it has named none.</summary>
        public bool TryGetExtra(byte id, out ExtraPart part)
        {
            part = default;
            if (id < ExtraPartsCodec.MinId || id > ExtraPartsCodec.MaxId || !_extraHeard[id - ExtraPartsCodec.MinId]) return false;
            part = _extras[id - ExtraPartsCodec.MinId];
            return true;
        }

        // What belongs to one scan only: another scan's ids mean other things.
        private void ForgetScan()
        {
            Array.Clear(_corrections, 0, _corrections.Length);
            Array.Clear(_counter, 0, _counter.Length);
            Array.Clear(_extraHeard, 0, _extraHeard.Length);
            _correctionsHeard = false;
        }

        public void Reset()
        {
            Array.Clear(_posed, 0, _posed.Length);
            ForgetScan();
            for (int i = 0; i < _scale.Length; i++) _scale[i] = 1f;
            SizesRevision = 0;
            Superseded = UnknownIds = 0;
            HasStatus = false;
            Status = default;
        }
    }
}
