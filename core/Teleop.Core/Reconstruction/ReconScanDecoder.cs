using System;
using System.Buffers.Binary;
using System.Numerics;
using System.Runtime.InteropServices;
using System.Text;

// C# 9: block-scoped namespace only. File-scoped namespaces (namespace X;) are C# 10
// and will not compile in Unity 2022.3.
namespace Teleop.Core.Reconstruction
{
    /// <summary>A scan file that breaks docs/recon-scan-format.md. The message says which rule.</summary>
    public sealed class ReconScanFormatException : FormatException
    {
        public ReconScanFormatException(string message) : base(message)
        {
        }
    }

    /// <summary>
    /// Decodes the headset scan file, version 1 (docs/recon-scan-format.md; docs/adr/0040 amendment 3, item 6). Bytes in,
    /// arrays out: the host reads the file, Core does no I/O. Every rule of the format is checked before anything is
    /// returned, so a file is taken whole or refused whole. robot/recon/teleop_recon/scan_file.py writes the format, and
    /// robot/recon/golden/scan-v1.tscan pins the two together.
    /// </summary>
    public static class ReconScanDecoder
    {
        public const int Version = 1;
        public const int HeaderBytes = 48;

        /// <summary>How far captured_utc_ms may run ahead of built_utc_ms: the recording and build hosts keep separate clocks.</summary>
        public const long ClockSkewMs = 60_000;
        public const int MaxParts = 1024;
        public const int MaxJoints = 64;
        public const int MaxTextureSide = 4096;

        private const int PartRecordBytes = 64;
        private const int JointRecordBytes = 12;
        private const byte FlagOptional = 1;
        private const byte FlagHasClass = 2;
        private const byte FlagUnlit = 4;
        private const byte MaxVertexClass = 2;

        private static readonly UTF8Encoding StrictUtf8 = new UTF8Encoding(false, true);
        private static readonly byte[] PngSignature = { 0x89, (byte)'P', (byte)'N', (byte)'G', 0x0D, 0x0A, 0x1A, 0x0A };

        /// <summary>True when <paramref name="data"/> starts with the scan file's magic.</summary>
        public static bool HasMagic(ReadOnlySpan<byte> data) =>
            data.Length >= 4 && data[0] == (byte)'T' && data[1] == (byte)'S' && data[2] == (byte)'C' && data[3] == (byte)'N';

        /// <summary>Decode and check a whole scan file. Throws <see cref="ReconScanFormatException"/> when it breaks the format.</summary>
        public static ReconScan Decode(ReadOnlySpan<byte> data)
        {
            if (data.Length < HeaderBytes)
            {
                throw Fail("shorter than the header");
            }

            if (!HasMagic(data))
            {
                throw Fail("not a scan file (magic)");
            }

            int version = BinaryPrimitives.ReadUInt16LittleEndian(data.Slice(4));
            if (version != Version)
            {
                throw Fail($"version {version}; this decoder reads {Version}");
            }

            if (BinaryPrimitives.ReadUInt16LittleEndian(data.Slice(6)) != 0 || BinaryPrimitives.ReadUInt32LittleEndian(data.Slice(28)) != 0)
            {
                throw Fail("header flags or reserved field not zero");
            }

            long total = BinaryPrimitives.ReadUInt32LittleEndian(data.Slice(8));
            if (total != data.Length)
            {
                throw Fail($"the header says {total} bytes, the file has {data.Length} (cut short?)");
            }

            long partCount = BinaryPrimitives.ReadUInt32LittleEndian(data.Slice(12));
            long jointCount = BinaryPrimitives.ReadUInt32LittleEndian(data.Slice(16));
            if (partCount < 1 || partCount > MaxParts || jointCount > MaxJoints)
            {
                throw Fail("part or joint count out of range");
            }

            long manifestOffset = BinaryPrimitives.ReadUInt32LittleEndian(data.Slice(20));
            long manifestBytes = BinaryPrimitives.ReadUInt32LittleEndian(data.Slice(24));
            long builtUtcMs = BinaryPrimitives.ReadInt64LittleEndian(data.Slice(32));
            long capturedUtcMs = BinaryPrimitives.ReadInt64LittleEndian(data.Slice(40));
            if (builtUtcMs <= 0 || capturedUtcMs <= 0)
            {
                throw Fail("built_utc_ms and captured_utc_ms must be after 1970");
            }

            if (capturedUtcMs > builtUtcMs + ClockSkewMs)
            {
                throw Fail($"captured_utc_ms is {(capturedUtcMs - builtUtcMs) / 1000} s after built_utc_ms: a scan is built from frames recorded before it");
            }

            int at = HeaderBytes;
            string scanId = ReadString(data, ref at, "scan_id");
            string frame = ReadString(data, ref at, "frame");
            string environment = ReadString(data, ref at, "environment");
            if (frame.Length == 0)
            {
                throw Fail("the frame is empty");
            }

            var joints = new ReconScanJoint[jointCount];
            for (int i = 0; i < jointCount; i++)
            {
                ReadOnlySpan<byte> r = Take(data, ref at, JointRecordBytes, "a joint record");
                int motorId = BinaryPrimitives.ReadInt32LittleEndian(r);
                float offset = ReadFloat(r.Slice(4));
                float zero = ReadFloat(r.Slice(8));
                string role = ReadString(data, ref at, "a joint role");
                if (!IsFinite(offset) || !IsFinite(zero))
                {
                    throw Fail($"joint {role}: offset or profile zero is not finite");
                }

                joints[i] = new ReconScanJoint(motorId, role, offset, zero);
            }

            var names = new string[partCount];
            var labels = new string[partCount];
            var records = new int[partCount];
            for (int i = 0; i < partCount; i++)
            {
                names[i] = ReadString(data, ref at, "a part name");
                labels[i] = ReadString(data, ref at, "a part label");
                records[i] = at;
                Take(data, ref at, PartRecordBytes, "a part record");
                if (names[i].Length == 0)
                {
                    throw Fail($"part {i} has no name");
                }

                for (int k = 0; k < i; k++)
                {
                    if (names[k] == names[i])
                    {
                        throw Fail($"part name {names[i]} is repeated");
                    }
                }
            }

            int tableEnd = at;
            if (manifestBytes < 1)
            {
                throw Fail("the manifest is empty");
            }

            CheckBlob(manifestOffset, manifestBytes, tableEnd, data.Length, "the manifest");
            string manifest = DecodeUtf8(data.Slice((int)manifestOffset, (int)manifestBytes), "the manifest");

            var parts = new ReconScanPart[partCount];
            for (int i = 0; i < partCount; i++)
            {
                parts[i] = ReadPart(data, records[i], names[i], labels[i], tableEnd);
            }

            return new ReconScan(version, builtUtcMs, capturedUtcMs, scanId, frame, environment, joints, parts, manifest);
        }

        private static ReconScanPart ReadPart(ReadOnlySpan<byte> data, int record, string name, string label, int tableEnd)
        {
            ReadOnlySpan<byte> r = data.Slice(record, PartRecordBytes);
            byte tag = r[0];
            byte flags = r[1];
            int maxMips = r[2];
            if (tag > (byte)ReconScanTag.Mixed || (flags & ~(FlagOptional | FlagHasClass | FlagUnlit)) != 0 || r[3] != 0)
            {
                throw Fail($"part {name}: tag, flags or reserved byte invalid");
            }

            bool hasClass = (flags & FlagHasClass) != 0;
            long n = BinaryPrimitives.ReadUInt32LittleEndian(r.Slice(4));
            long m = BinaryPrimitives.ReadUInt32LittleEndian(r.Slice(8));
            if (n < 3 || m < 3 || m % 3 != 0)
            {
                throw Fail($"part {name}: vertex or index count invalid");
            }

            var boundsMin = new Vector3(ReadFloat(r.Slice(12)), ReadFloat(r.Slice(16)), ReadFloat(r.Slice(20)));
            var boundsMax = new Vector3(ReadFloat(r.Slice(24)), ReadFloat(r.Slice(28)), ReadFloat(r.Slice(32)));
            float share = ReadFloat(r.Slice(36));
            if (!IsFinite(boundsMin.X) || !IsFinite(boundsMin.Y) || !IsFinite(boundsMin.Z)
                || !IsFinite(boundsMax.X) || !IsFinite(boundsMax.Y) || !IsFinite(boundsMax.Z))
            {
                throw Fail($"part {name}: bounding box not finite");
            }

            if (!float.IsNaN(share) && (share < 0f || share > 1f))
            {
                throw Fail($"part {name}: texel_completed_share out of range");
            }

            long geometryOffset = BinaryPrimitives.ReadUInt32LittleEndian(r.Slice(40));
            long geometryBytes = BinaryPrimitives.ReadUInt32LittleEndian(r.Slice(44));
            long textureOffset = BinaryPrimitives.ReadUInt32LittleEndian(r.Slice(48));
            long textureBytes = BinaryPrimitives.ReadUInt32LittleEndian(r.Slice(52));
            long classOffset = BinaryPrimitives.ReadUInt32LittleEndian(r.Slice(56));
            long classBytes = BinaryPrimitives.ReadUInt32LittleEndian(r.Slice(60));

            if (geometryBytes != 32 * n + (hasClass ? n : 0) + 4 * m)
            {
                throw Fail($"part {name}: geometry size does not match its counts");
            }

            if ((textureBytes == 0 && textureOffset != 0) || (classBytes == 0 && classOffset != 0) || (classBytes != 0 && textureBytes == 0))
            {
                throw Fail($"part {name}: texture fields invalid");
            }

            CheckBlob(geometryOffset, geometryBytes, tableEnd, data.Length, $"part {name} geometry");
            if (textureBytes != 0)
            {
                CheckBlob(textureOffset, textureBytes, tableEnd, data.Length, $"part {name} texture");
            }

            if (classBytes != 0)
            {
                CheckBlob(classOffset, classBytes, tableEnd, data.Length, $"part {name} class texture");
            }

            int vertices = (int)n;
            int indexCount = (int)m;
            ReadOnlySpan<byte> g = data.Slice((int)geometryOffset, (int)geometryBytes);
            float[] positions = ReadFloats(g.Slice(0, 12 * vertices), 3 * vertices);
            float[] normals = ReadFloats(g.Slice(12 * vertices, 12 * vertices), 3 * vertices);
            float[] uvs = ReadFloats(g.Slice(24 * vertices, 8 * vertices), 2 * vertices);
            if (!AllFinite(positions) || !AllFinite(normals) || !AllFinite(uvs))
            {
                throw Fail($"part {name}: a position, normal or uv is NaN or infinite");
            }

            int p = 32 * vertices;
            byte[]? classes = null;
            if (hasClass)
            {
                classes = g.Slice(p, vertices).ToArray();
                foreach (byte c in classes)
                {
                    if (c > MaxVertexClass)
                    {
                        throw Fail($"part {name}: a vertex class is above {MaxVertexClass}");
                    }
                }

                p += vertices;
            }

            var indices = new int[indexCount];
            ReadOnlySpan<byte> ib = g.Slice(p, 4 * indexCount);
            for (int k = 0; k < indexCount; k++)
            {
                uint v = BinaryPrimitives.ReadUInt32LittleEndian(ib.Slice(4 * k));
                if (v >= (uint)vertices)
                {
                    throw Fail($"part {name}: an index is not below the vertex count");
                }

                indices[k] = (int)v;
            }

            byte[]? texture = null;
            byte[]? classTexture = null;
            if (textureBytes != 0)
            {
                texture = data.Slice((int)textureOffset, (int)textureBytes).ToArray();
                (int w, int h) = PngSize(texture, $"part {name} texture");
                if (classBytes != 0)
                {
                    classTexture = data.Slice((int)classOffset, (int)classBytes).ToArray();
                    if (PngSize(classTexture, $"part {name} class texture") != (w, h))
                    {
                        throw Fail($"part {name}: the class texture is not the colour texture's size");
                    }
                }
            }

            return new ReconScanPart(name, label, (ReconScanTag)tag, (flags & FlagOptional) != 0, (flags & FlagUnlit) != 0, maxMips,
                boundsMin, boundsMax, share, positions, normals, uvs, classes, indices, texture, classTexture);
        }

        /// <summary>A PNG's width and height from its IHDR, checked against the format's limits.</summary>
        public static (int Width, int Height) PngSize(ReadOnlySpan<byte> png, string what)
        {
            if (png.Length < 33 || !png.Slice(0, 8).SequenceEqual(PngSignature)
                || png[12] != (byte)'I' || png[13] != (byte)'H' || png[14] != (byte)'D' || png[15] != (byte)'R')
            {
                throw Fail($"{what} is not a PNG");
            }

            long width = BinaryPrimitives.ReadUInt32BigEndian(png.Slice(16));
            long height = BinaryPrimitives.ReadUInt32BigEndian(png.Slice(20));
            if (width < 1 || width > MaxTextureSide || height < 1 || height > MaxTextureSide)
            {
                throw Fail($"{what} is {width}x{height}: each side must be 1 to {MaxTextureSide} px");
            }

            return ((int)width, (int)height);
        }

        private static void CheckBlob(long offset, long length, int tableEnd, int fileLength, string what)
        {
            if (offset < tableEnd || offset + length > fileLength)
            {
                throw Fail($"{what} is outside the file or overlaps the table");
            }
        }

        private static ReadOnlySpan<byte> Take(ReadOnlySpan<byte> data, ref int at, int n, string what)
        {
            if (n < 0 || at + (long)n > data.Length)
            {
                throw Fail($"{what} runs past the end of the file");
            }

            ReadOnlySpan<byte> s = data.Slice(at, n);
            at += n;
            return s;
        }

        private static string ReadString(ReadOnlySpan<byte> data, ref int at, string what)
        {
            int n = BinaryPrimitives.ReadUInt16LittleEndian(Take(data, ref at, 2, what));
            return DecodeUtf8(Take(data, ref at, n, what), what);
        }

        private static string DecodeUtf8(ReadOnlySpan<byte> bytes, string what)
        {
            try
            {
                return StrictUtf8.GetString(bytes);
            }
            catch (DecoderFallbackException)
            {
                throw Fail($"{what} is not UTF-8");
            }
        }

        private static float ReadFloat(ReadOnlySpan<byte> s) =>
            BitConverter.Int32BitsToSingle(BinaryPrimitives.ReadInt32LittleEndian(s));

        private static float[] ReadFloats(ReadOnlySpan<byte> s, int count)
        {
            var result = new float[count];
            if (BitConverter.IsLittleEndian)
            {
                MemoryMarshal.Cast<byte, float>(s).CopyTo(result);
            }
            else
            {
                for (int i = 0; i < count; i++)
                {
                    result[i] = ReadFloat(s.Slice(4 * i));
                }
            }

            return result;
        }

        private static bool IsFinite(float v) => !float.IsNaN(v) && !float.IsInfinity(v);

        private static bool AllFinite(float[] values)
        {
            foreach (float v in values)
            {
                if (!IsFinite(v))
                {
                    return false;
                }
            }

            return true;
        }

        private static ReconScanFormatException Fail(string message) => new ReconScanFormatException(message);
    }
}
