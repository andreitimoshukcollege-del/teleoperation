using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using SVec = System.Numerics.Vector3;
using SQuat = System.Numerics.Quaternion;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.XR.Editor
{
    /// <summary>
    /// One scene reconstruction exported for the headset (format <c>teleop-recon-scan</c>, version 0): <c>manifest.json</c>
    /// beside one <c>&lt;part&gt;.bin</c> and <c>&lt;part&gt;.png</c> per part. Everything here is in the export's own
    /// <see cref="Frame"/> (a URDF link of the JetRover), metres, ROS axes (x forward, y left, z up, right-handed); nothing is
    /// converted to Unity's axes in this file. <see cref="XrReconScanSetup"/> does that, through <c>CoordConversion</c>.
    /// <para>A part's <c>.bin</c> is little-endian with no header: <c>float32 positions[3N]</c>, <c>float32 normals[3N]</c>,
    /// <c>float32 uv[2N]</c> (v = 0 is the PNG's bottom row), <c>uint8 class[N]</c> when <c>has_class</c>, then
    /// <c>uint32 indices[M]</c>, counter-clockwise seen from outside in the right-handed frame.</para>
    /// </summary>
    internal sealed class ReconScanManifest
    {
        public sealed class Part
        {
            public string Name, File, Texture, Tag, Label;
            public bool Optional, HasClass;
            public int VertexCount, IndexCount;
        }

        public sealed class CheckPoint
        {
            public Dictionary<string, double> JointsRad = new Dictionary<string, double>();
            public string Link, Source;
            public SVec Position;
            public SQuat? Rotation;
        }

        /// <summary>A rigid transform in the export frame: <c>p_frame = Rotation * p_link + Translation</c>.</summary>
        public readonly struct Rigid
        {
            public readonly SVec Translation;
            public readonly SQuat Rotation;
            public Rigid(SVec t, SQuat q) { Translation = t; Rotation = SQuat.Normalize(q); }
            public SVec Apply(SVec p) => SVec.Transform(p, Rotation) + Translation;
            public SVec ApplyInverse(SVec p) => SVec.Transform(p - Translation, SQuat.Conjugate(Rotation));
            public SVec RotateInverse(SVec n) => SVec.Transform(n, SQuat.Conjugate(Rotation));
        }

        public string ScanId, Frame, Culling;
        public readonly Dictionary<string, Rigid> LinksAtZero = new Dictionary<string, Rigid>();
        public readonly Dictionary<string, double> JointOffsetsDeg = new Dictionary<string, double>();
        public readonly Dictionary<string, int> JointMotorIds = new Dictionary<string, int>();
        public readonly List<CheckPoint> CheckPoints = new List<CheckPoint>();
        public readonly List<Part> Parts = new List<Part>();

        public static ReconScanManifest Load(string folder)
        {
            string path = Path.Combine(folder, "manifest.json");
            var root = MiniJson.Parse(System.IO.File.ReadAllText(path)) as Dictionary<string, object>
                ?? throw new InvalidDataException($"{path}: not a JSON object");
            var m = new ReconScanManifest();
            string format = Str(root, "format", "");
            if (format != "teleop-recon-scan") throw new InvalidDataException($"{path}: format '{format}', expected teleop-recon-scan");
            if (Num(root, "version", -1) != 0) throw new InvalidDataException($"{path}: version {Num(root, "version", -1)}, this importer reads version 0");
            if (root.TryGetValue("units", out object units) && (units as string) != "m") throw new InvalidDataException($"{path}: units '{units}', expected m");
            m.ScanId = Str(root, "scan_id", Path.GetFileName(Path.GetFullPath(folder).TrimEnd('/', '\\')));
            m.Frame = Str(root, "frame", null) ?? throw new InvalidDataException($"{path}: no frame");
            m.Culling = root.TryGetValue("render_hint", out object hint) && hint is Dictionary<string, object> h ? Str(h, "culling", "back") : "back";

            if (root.TryGetValue("urdf_links_at_zero", out object links) && links is Dictionary<string, object> lz)
            {
                foreach (KeyValuePair<string, object> kv in lz)
                {
                    var pose = (Dictionary<string, object>)kv.Value;
                    double[] t = Nums(pose["xyz"], 3), q = Nums(pose["quat_xyzw"], 4);
                    m.LinksAtZero[kv.Key] = new Rigid(new SVec((float)t[0], (float)t[1], (float)t[2]), new SQuat((float)q[0], (float)q[1], (float)q[2], (float)q[3]));
                }
            }

            if (root.TryGetValue("joint_offsets_deg", out object offs) && offs is Dictionary<string, object> od)
            {
                foreach (KeyValuePair<string, object> kv in od) m.JointOffsetsDeg[kv.Key] = Convert.ToDouble(kv.Value, CultureInfo.InvariantCulture);
            }

            if (root.TryGetValue("joint_motor_ids", out object ids) && ids is Dictionary<string, object> idd)
            {
                foreach (KeyValuePair<string, object> kv in idd) m.JointMotorIds[kv.Key] = (int)Convert.ToDouble(kv.Value, CultureInfo.InvariantCulture);
            }

            if (root.TryGetValue("check_points", out object cps) && cps is List<object> cpl)
            {
                foreach (Dictionary<string, object> c in cpl)
                {
                    var cp = new CheckPoint { Link = Str(c, "link", ""), Source = Str(c, "source", "") };
                    foreach (KeyValuePair<string, object> kv in (Dictionary<string, object>)c["joints_rad"])
                        cp.JointsRad[kv.Key] = Convert.ToDouble(kv.Value, CultureInfo.InvariantCulture);
                    double[] p = Nums(c["xyz"], 3);
                    cp.Position = new SVec((float)p[0], (float)p[1], (float)p[2]);
                    if (c.TryGetValue("quat_xyzw", out object qv) && qv is List<object>)
                    {
                        double[] q = Nums(qv, 4);
                        cp.Rotation = SQuat.Normalize(new SQuat((float)q[0], (float)q[1], (float)q[2], (float)q[3]));
                    }
                    m.CheckPoints.Add(cp);
                }
            }

            var parts = root.TryGetValue("parts", out object pl) ? pl as List<object> : null;
            if (parts == null || parts.Count == 0) throw new InvalidDataException($"{path}: no parts");
            foreach (Dictionary<string, object> p in parts)
            {
                var part = new Part
                {
                    Name = Str(p, "name", null), File = Str(p, "file", null), Texture = Str(p, "texture", null),
                    Tag = Str(p, "tag", ""), Label = Str(p, "label", ""),
                    Optional = p.TryGetValue("optional", out object o) && o is bool ob && ob,
                    HasClass = p.TryGetValue("has_class", out object hc) && hc is bool hb && hb,
                    VertexCount = (int)Num(p, "vertex_count", -1), IndexCount = (int)Num(p, "index_count", -1),
                };
                if (string.IsNullOrEmpty(part.Name) || string.IsNullOrEmpty(part.File) || part.VertexCount <= 0 || part.IndexCount <= 0 || part.IndexCount % 3 != 0)
                    throw new InvalidDataException($"{path}: part '{part.Name}' lacks name, file, vertex_count or a whole number of triangles");
                foreach (char ch in part.Name)
                {
                    if (!char.IsLetterOrDigit(ch) && ch != '_' && ch != '-') throw new InvalidDataException($"{path}: part name '{part.Name}' is not a plain file name");
                }
                m.Parts.Add(part);
            }
            return m;
        }

        /// <summary>A part's buffers, still in the export frame and winding.</summary>
        public sealed class Buffers
        {
            public SVec[] Positions, Normals;
            public float[] Uv; // 2N
            public byte[] Class;
            public uint[] Indices;
        }

        public static Buffers Read(string folder, Part part)
        {
            string path = Path.Combine(folder, part.File);
            byte[] bytes = System.IO.File.ReadAllBytes(path);
            int n = part.VertexCount, m = part.IndexCount;
            long expected = 4L * (3 * n + 3 * n + 2 * n) + (part.HasClass ? n : 0) + 4L * m;
            if (bytes.Length != expected) throw new InvalidDataException($"{path}: {bytes.Length} bytes, the manifest's counts say {expected}");
            if (!BitConverter.IsLittleEndian) throw new PlatformNotSupportedException("big-endian host");
            var b = new Buffers { Positions = new SVec[n], Normals = new SVec[n], Uv = new float[2 * n], Indices = new uint[m] };
            int at = 0;
            for (int i = 0; i < n; i++, at += 12) b.Positions[i] = new SVec(BitConverter.ToSingle(bytes, at), BitConverter.ToSingle(bytes, at + 4), BitConverter.ToSingle(bytes, at + 8));
            for (int i = 0; i < n; i++, at += 12) b.Normals[i] = new SVec(BitConverter.ToSingle(bytes, at), BitConverter.ToSingle(bytes, at + 4), BitConverter.ToSingle(bytes, at + 8));
            Buffer.BlockCopy(bytes, at, b.Uv, 0, 8 * n); at += 8 * n;
            if (part.HasClass) { b.Class = new byte[n]; Buffer.BlockCopy(bytes, at, b.Class, 0, n); at += n; }
            Buffer.BlockCopy(bytes, at, b.Indices, 0, 4 * m);
            foreach (uint i in b.Indices)
            {
                if (i >= n) throw new InvalidDataException($"{path}: index {i} past its {n} vertices");
            }
            return b;
        }

        private static string Str(Dictionary<string, object> o, string key, string fallback) => o.TryGetValue(key, out object v) && v is string s ? s : fallback;
        private static double Num(Dictionary<string, object> o, string key, double fallback) => o.TryGetValue(key, out object v) && v is double d ? d : fallback;

        private static double[] Nums(object v, int count)
        {
            var list = v as List<object> ?? throw new InvalidDataException("expected a number array");
            if (list.Count != count) throw new InvalidDataException($"expected {count} numbers, got {list.Count}");
            var r = new double[count];
            for (int i = 0; i < count; i++) r[i] = Convert.ToDouble(list[i], CultureInfo.InvariantCulture);
            return r;
        }

        /// <summary>
        /// The smallest JSON reader that covers the manifest: objects (string keys), arrays, strings, numbers (as double),
        /// true, false, null. The editor has only <c>JsonUtility</c>, which cannot read a manifest keyed by link name.
        /// </summary>
        internal static class MiniJson
        {
            public static object Parse(string text)
            {
                int i = 0;
                object v = Value(text, ref i);
                Skip(text, ref i);
                if (i != text.Length) throw new InvalidDataException($"JSON: trailing characters at {i}");
                return v;
            }

            private static void Skip(string s, ref int i)
            {
                while (i < s.Length && char.IsWhiteSpace(s[i])) i++;
            }

            private static object Value(string s, ref int i)
            {
                Skip(s, ref i);
                if (i >= s.Length) throw new InvalidDataException("JSON: unexpected end");
                char c = s[i];
                if (c == '{')
                {
                    var o = new Dictionary<string, object>();
                    i++;
                    Skip(s, ref i);
                    if (s[i] == '}') { i++; return o; }
                    while (true)
                    {
                        Skip(s, ref i);
                        string key = Text(s, ref i);
                        Skip(s, ref i);
                        if (s[i++] != ':') throw new InvalidDataException($"JSON: ':' expected at {i - 1}");
                        o[key] = Value(s, ref i);
                        Skip(s, ref i);
                        if (s[i] == ',') { i++; continue; }
                        if (s[i] == '}') { i++; return o; }
                        throw new InvalidDataException($"JSON: ',' or '}}' expected at {i}");
                    }
                }
                if (c == '[')
                {
                    var a = new List<object>();
                    i++;
                    Skip(s, ref i);
                    if (s[i] == ']') { i++; return a; }
                    while (true)
                    {
                        a.Add(Value(s, ref i));
                        Skip(s, ref i);
                        if (s[i] == ',') { i++; continue; }
                        if (s[i] == ']') { i++; return a; }
                        throw new InvalidDataException($"JSON: ',' or ']' expected at {i}");
                    }
                }
                if (c == '"') return Text(s, ref i);
                if (string.CompareOrdinal(s, i, "true", 0, 4) == 0) { i += 4; return true; }
                if (string.CompareOrdinal(s, i, "false", 0, 5) == 0) { i += 5; return false; }
                if (string.CompareOrdinal(s, i, "null", 0, 4) == 0) { i += 4; return null; }
                if (string.CompareOrdinal(s, i, "NaN", 0, 3) == 0) { i += 3; return double.NaN; }
                int start = i;
                while (i < s.Length && "+-0123456789.eE".IndexOf(s[i]) >= 0) i++;
                if (start == i) throw new InvalidDataException($"JSON: unexpected '{c}' at {i}");
                return double.Parse(s.Substring(start, i - start), NumberStyles.Float, CultureInfo.InvariantCulture);
            }

            private static string Text(string s, ref int i)
            {
                if (s[i] != '"') throw new InvalidDataException($"JSON: string expected at {i}");
                i++;
                var sb = new StringBuilder();
                while (s[i] != '"')
                {
                    char c = s[i++];
                    if (c != '\\') { sb.Append(c); continue; }
                    char e = s[i++];
                    switch (e)
                    {
                        case 'n': sb.Append('\n'); break;
                        case 't': sb.Append('\t'); break;
                        case 'r': sb.Append('\r'); break;
                        case 'b': sb.Append('\b'); break;
                        case 'f': sb.Append('\f'); break;
                        case 'u': sb.Append((char)Convert.ToInt32(s.Substring(i, 4), 16)); i += 4; break;
                        default: sb.Append(e); break;
                    }
                }
                i++;
                return sb.ToString();
            }
        }
    }
}
