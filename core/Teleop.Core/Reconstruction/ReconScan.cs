using System.Collections.Generic;
using System.Numerics;

// C# 9: block-scoped namespace only. File-scoped namespaces (namespace X;) are C# 10
// and will not compile in Unity 2022.3.
namespace Teleop.Core.Reconstruction
{
    /// <summary>What a part's surface is made of (docs/recon-scan-format.md, "Tags").</summary>
    public enum ReconScanTag
    {
        /// <summary>Geometry and colour both from the cameras.</summary>
        Measured = 0,

        /// <summary>Colour invented and geometry not measured.</summary>
        Completed = 1,

        /// <summary>Anything in between; the completion PNG says which texels were completed.</summary>
        Mixed = 2,
    }

    /// <summary>One joint the scan's forward kinematics used (docs/recon-scan-format.md, "Table").</summary>
    public sealed class ReconScanJoint
    {
        public ReconScanJoint(int motorId, string role, float offsetDegrees, float profileZeroDegrees)
        {
            MotorId = motorId;
            Role = role;
            OffsetDegrees = offsetDegrees;
            ProfileZeroDegrees = profileZeroDegrees;
        }

        /// <summary>The joint's motor id, as <c>JointSample</c> and the robot profile key it.</summary>
        public int MotorId { get; }

        /// <summary>The URDF joint's role: base_yaw, proximal, distal, wrist, roll, gripper.</summary>
        public string Role { get; }

        /// <summary>The calibration offset the scan used: FK angle = reading + offset.</summary>
        public float OffsetDegrees { get; }

        /// <summary>The robot profile's zero for this motor when the readings were taken, in degrees.</summary>
        public float ProfileZeroDegrees { get; }

        /// <summary>
        /// The servo angle the scan treats as this joint's zero, relative to the servo's own: the profile's zero minus the
        /// offset. RobotHost reports a reading as the servo's angle minus the profile's zero, so an app whose profile zero
        /// equals this draws the arm where the scan put it.
        /// </summary>
        public float EffectiveZeroDegrees => ProfileZeroDegrees - OffsetDegrees;
    }

    /// <summary>
    /// One mesh of a scan, in the scan's frame: ROS axes (x forward, y left, z up), metres, triangles counter-clockwise seen
    /// from the side their normals point to. The arrays are the decoder's own; treat them as read-only.
    /// </summary>
    public sealed class ReconScanPart
    {
        public ReconScanPart(string name, string label, ReconScanTag tag, bool optional, bool unlit, int maxMipLevels,
            Vector3 boundsMin, Vector3 boundsMax, float texelCompletedShare, float[] positions, float[] normals,
            float[] uvs, byte[]? classes, int[] indices, byte[]? texturePng, byte[]? classTexturePng)
        {
            Name = name;
            Label = label;
            Tag = tag;
            Optional = optional;
            Unlit = unlit;
            MaxMipLevels = maxMipLevels;
            BoundsMin = boundsMin;
            BoundsMax = boundsMax;
            TexelCompletedShare = texelCompletedShare;
            Positions = positions;
            Normals = normals;
            Uvs = uvs;
            Classes = classes;
            Indices = indices;
            TexturePng = texturePng;
            ClassTexturePng = classTexturePng;
        }

        public string Name { get; }
        public string Label { get; }
        public ReconScanTag Tag { get; }

        /// <summary>An assumed surface (a floor, a backdrop) the headset does not draw.</summary>
        public bool Optional { get; }

        /// <summary>The colour carries its own shading.</summary>
        public bool Unlit { get; }

        /// <summary>0 no limit, 1 no mipmaps, n at most n levels.</summary>
        public int MaxMipLevels { get; }

        public Vector3 BoundsMin { get; }
        public Vector3 BoundsMax { get; }

        /// <summary>The colour texture's share of completed texels, 0 to 1; NaN when unknown.</summary>
        public float TexelCompletedShare { get; }

        public int VertexCount => Positions.Length / 3;
        public int IndexCount => Indices.Length;

        /// <summary>3 floats a vertex.</summary>
        public float[] Positions { get; }

        /// <summary>3 floats a vertex, unit length.</summary>
        public float[] Normals { get; }

        /// <summary>2 floats a vertex; v = 0 is the PNG's bottom row.</summary>
        public float[] Uvs { get; }

        /// <summary>One byte a vertex (0 measured, 1 completed, 2 assumed), or null when the part has none.</summary>
        public byte[]? Classes { get; }

        /// <summary>3 a triangle, each below <see cref="VertexCount"/>.</summary>
        public int[] Indices { get; }

        /// <summary>The colour PNG's bytes (8-bit sRGB), or null.</summary>
        public byte[]? TexturePng { get; }

        /// <summary>The completion PNG's bytes (8-bit grey, 255 = completed, the colour PNG's size), or null.</summary>
        public byte[]? ClassTexturePng { get; }
    }

    /// <summary>A decoded scan file (docs/recon-scan-format.md). Made only by <see cref="ReconScanDecoder.Decode"/>.</summary>
    public sealed class ReconScan
    {
        internal ReconScan(int version, long builtUtcUnixMs, long capturedUtcUnixMs, string scanId, string frame, string environment,
            ReconScanJoint[] joints, ReconScanPart[] parts, string manifestJson)
        {
            Version = version;
            BuiltUtcUnixMs = builtUtcUnixMs;
            CapturedUtcUnixMs = capturedUtcUnixMs;
            ScanId = scanId;
            Frame = frame;
            Environment = environment;
            _joints = joints;
            _parts = parts;
            ManifestJson = manifestJson;
        }

        private readonly ReconScanJoint[] _joints;
        private readonly ReconScanPart[] _parts;

        public int Version { get; }

        /// <summary>When the scan was built: Unix time in milliseconds, UTC.</summary>
        public long BuiltUtcUnixMs { get; }

        /// <summary>When the scene was recorded: the newest camera frame the scan used, Unix ms UTC. The scan's age counts from it.</summary>
        public long CapturedUtcUnixMs { get; }

        public string ScanId { get; }

        /// <summary>The frame the positions are in: <c>base_link</c>.</summary>
        public string Frame { get; }

        /// <summary>The place's name; may be empty.</summary>
        public string Environment { get; }

        public IReadOnlyList<ReconScanJoint> Joints => _joints;
        public IReadOnlyList<ReconScanPart> Parts => _parts;

        /// <summary>The manifest's JSON, never parsed here. The table is authoritative.</summary>
        public string ManifestJson { get; }

        /// <summary>The joint with this motor id, or null.</summary>
        public ReconScanJoint? JointForMotor(int motorId)
        {
            foreach (ReconScanJoint j in _joints)
            {
                if (j.MotorId == motorId)
                {
                    return j;
                }
            }

            return null;
        }
    }
}
