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
    /// What the editor preview reads from a scan file's embedded manifest (docs/recon-scan-format.md): the frame, the joint
    /// offsets and motor ids, <c>urdf_links_at_zero</c>, and the check points (a joint reading and where the scan's
    /// calibration put a URDF link for it). Everything is in the scan's frame, metres, ROS axes; nothing is converted to
    /// Unity's axes here. The geometry and textures are Core's (<c>ReconScanDecoder</c>); this exists only because the
    /// check points are free-form JSON that Core keeps as a string.
    /// </summary>
    internal sealed class ReconScanManifest
    {
        public sealed class CheckPoint
        {
            public Dictionary<string, double> JointsRad = new Dictionary<string, double>();
            public string Link, Source;
            public SVec Position;
            public SQuat? Rotation;
        }

        /// <summary>A rigid transform in the scan frame: <c>p_frame = Rotation * p_link + Translation</c>.</summary>
        public readonly struct Rigid
        {
            public readonly SVec Translation;
            public readonly SQuat Rotation;
            public Rigid(SVec t, SQuat q) { Translation = t; Rotation = SQuat.Normalize(q); }
            public SVec Apply(SVec p) => SVec.Transform(p, Rotation) + Translation;
            public SVec ApplyInverse(SVec p) => SVec.Transform(p - Translation, SQuat.Conjugate(Rotation));
            public SVec RotateInverse(SVec n) => SVec.Transform(n, SQuat.Conjugate(Rotation));
        }

        public string ScanId, Frame;
        public readonly Dictionary<string, Rigid> LinksAtZero = new Dictionary<string, Rigid>();
        public readonly Dictionary<string, double> JointOffsetsDeg = new Dictionary<string, double>();
        public readonly Dictionary<string, int> JointMotorIds = new Dictionary<string, int>();
        public readonly List<CheckPoint> CheckPoints = new List<CheckPoint>();

        /// <summary>Reads the manifest JSON of a version 1 scan file (<c>ReconScan.ManifestJson</c>).</summary>
        public static ReconScanManifest FromJson(string json, string what)
        {
            var root = MiniJson.Parse(json) as Dictionary<string, object>
                ?? throw new InvalidDataException($"{what}: the manifest is not a JSON object");
            var m = new ReconScanManifest();
            string format = Str(root, "format", "");
            if (format != "teleop-recon-scan") throw new InvalidDataException($"{what}: format '{format}', expected teleop-recon-scan");
            if (Num(root, "version", -1) != 1) throw new InvalidDataException($"{what}: manifest version {Num(root, "version", -1)}, expected 1");
            m.ScanId = Str(root, "scan_id", "");
            m.Frame = Str(root, "frame", null) ?? throw new InvalidDataException($"{what}: no frame");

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
            return m;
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
