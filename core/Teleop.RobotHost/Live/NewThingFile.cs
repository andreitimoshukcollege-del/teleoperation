#nullable enable
using System;
using System.Buffers.Binary;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Numerics;
using System.Security.Cryptography;
using System.Text;
using System.Text.Encodings.Web;
using System.Text.Json;
using System.Text.Json.Nodes;
using Teleop.Core.Reconstruction;

namespace Teleop.RobotHost.Live
{
    /// <summary>
    /// The file of a thing the scan never had (docs/adr/0041 section 11): a <c>.tscan</c> of one part in base_link with a <c>physics</c>
    /// block of one hull, which the simulation makes solid and the headset draws. From the live scan's rough hull (solid, in
    /// the colours the cameras saw), or from its finished part, whose mesh and picture stay as they are. <see cref="Outline"/> is the
    /// exception: a file for the headset only, of a thing that is not in the simulation. The files are used on this machine and in the
    /// headset, never edited; the format is docs/recon-scan-format.md. No clock: the caller gives the time.
    /// </summary>
    public sealed class NewThingFile
    {
        /// <summary>As the scan's own things have it (robot/recon, physics.py): kg/m3 of the pieces' volume, and the mass' limits.</summary>
        public const double Density = 300.0, MinMassKg = 0.010, MaxMassKg = 1.0;

        /// <summary>The simulation's limit for one piece.</summary>
        public const int MaxHullPoints = 64;

        private const double FlatMetres = 2e-6; // points this near to a face's plane are in it: the coordinates are rounded to 1e-6

        // An outline's own colour is hardly seen: 4x4 pixels of one grey.
        private static readonly byte[] Grey = Convert.FromBase64String(
            "iVBORw0KGgoAAAANSUhEUgAAAAQAAAAECAIAAAAmkwkpAAAAD0lEQVR42mOYhgQYiOMAANuSHCHOcx06AAAAAElFTkSuQmCC");

        private NewThingFile(byte[] bytes, Vector3 middle, Vector3[] hull, double massKg)
        {
            Bytes = bytes;
            Middle = middle;
            Hull = hull;
            MassKg = massKg;
        }

        public byte[] Bytes { get; }

        /// <summary>The middle of the part's bounds in base_link: where its body stands when the thing stands as in the file.</summary>
        public Vector3 Middle { get; }

        /// <summary>The solid's corners, from <see cref="Middle"/>.</summary>
        public Vector3[] Hull { get; }

        public double MassKg { get; }

        /// <summary>Without colours in the report: a turquoise that no table and few things have.</summary>
        internal static readonly (byte Red, byte Green, byte Blue) NoColour = (0, 170, 190);

        /// <summary>
        /// The rough hull of a report, solid. With the report's <paramref name="points"/> and their <paramref name="colours"/> (three
        /// bytes each) it is painted with them, else all of it is <see cref="NoColour"/>. Throws <see cref="FormatException"/> when it
        /// has no volume.
        /// </summary>
        public static NewThingFile Rough(string name, IReadOnlyList<Vector3> vertices, long utcMs, IReadOnlyList<Vector3>? points = null, byte[]? colours = null) =>
            FromHull(name, vertices, utcMs, ReconScanTag.Measured, p => points != null && points.Count > 0 && colours != null && colours.Length == 3 * points.Count
                ? PointColours.Paint(p, points, colours)
                : (Middles(p), PointColours.Plain(NoColour.Red, NoColour.Green, NoColour.Blue)));

        /// <summary>The rough hull as one that is all assumed, which the headset draws as an outline (docs/recon-scan-format.md).</summary>
        public static NewThingFile Outline(string name, IReadOnlyList<Vector3> vertices, long utcMs) =>
            FromHull(name, vertices, utcMs, ReconScanTag.Completed, p => (Middles(p), Grey));

        private static float[] Middles(float[] positions)
        {
            var uvs = new float[positions.Length / 3 * 2];
            Array.Fill(uvs, 0.5f);
            return uvs;
        }

        private static NewThingFile FromHull(string name, IReadOnlyList<Vector3> vertices, long utcMs, ReconScanTag tag, Func<float[], (float[] Uvs, byte[] Png)> paint)
        {
            Vector3[] corners = Reduce(vertices);
            var positions = new List<float>();
            var normals = new List<float>();
            foreach ((int a, int b, int c, Vector3 n) in Faces(corners))
            {
                foreach (int k in new[] { a, b, c })
                {
                    positions.AddRange(new[] { corners[k].X, corners[k].Y, corners[k].Z });
                    normals.AddRange(new[] { n.X, n.Y, n.Z });
                }
            }

            var indices = new int[positions.Count / 3];
            for (int k = 0; k < indices.Length; k++) indices[k] = k;
            float[] p = positions.ToArray();
            (Vector3 min, Vector3 max) = Bounds(p);
            (float[] uvs, byte[] png) = paint(p);
            return Make(new ReconScanPart(name, "new thing", tag, false, false, 1, min, max,
                tag == ReconScanTag.Completed ? 1f : 0f, p, normals.ToArray(), uvs, null, indices, png, null),
                name, corners, utcMs, utcMs, null);
        }

        /// <summary>The live scan's finished part with the block it lacks. Throws <see cref="FormatException"/> when it is not one.</summary>
        public static NewThingFile Finished(byte[] file, string sha256)
        {
            if (!string.Equals(Convert.ToHexString(SHA256.HashData(file)), sha256, StringComparison.OrdinalIgnoreCase)) throw new FormatException("its sha256 is not the announced one");
            ReconScan scan;
            try
            {
                scan = ReconScanDecoder.Decode(file);
            }
            catch (ReconScanFormatException e)
            {
                throw new FormatException(e.Message, e);
            }

            if (scan.Parts.Count != 1 || scan.Frame != "base_link") throw new FormatException($"it has {scan.Parts.Count} parts in the frame '{scan.Frame}', not one in base_link");
            ReconScanPart part = scan.Parts[0];
            var points = new Vector3[part.VertexCount];
            for (int k = 0; k < points.Length; k++) points[k] = new Vector3(part.Positions[3 * k], part.Positions[3 * k + 1], part.Positions[3 * k + 2]);
            return Make(part, scan.ScanId, Reduce(points), scan.BuiltUtcUnixMs, scan.CapturedUtcUnixMs, scan.ManifestJson);
        }

        private static NewThingFile Make(ReconScanPart part, string scanId, Vector3[] corners, long builtMs, long capturedMs, string? manifest)
        {
            Vector3 middle = (part.BoundsMin + part.BoundsMax) * 0.5f;
            var hull = new Vector3[corners.Length];
            for (int k = 0; k < hull.Length; k++) hull[k] = corners[k] - middle;
            (double volume, Vector3 com) = Solid(hull);
            double mass = Math.Round(Math.Clamp(volume * Density, MinMassKg, MaxMassKg), 4);

            JsonObject root = manifest != null && JsonNode.Parse(manifest) is JsonObject given ? given : new JsonObject();
            var points = new JsonArray();
            foreach (Vector3 v in hull) points.Add(Json(v));
            root["physics"] = new JsonObject { ["version"] = 1 }; // no friction: the scan's holds
            if (root["part_meta"] is not JsonObject metas) root["part_meta"] = metas = new JsonObject();
            if (metas[part.Name] is not JsonObject meta) metas[part.Name] = meta = new JsonObject();
            meta["physics"] = new JsonObject
            {
                ["movable"] = true, ["pieces"] = new JsonArray(new JsonObject { ["hull"] = points }), ["mass_kg"] = mass, ["com"] = Json(com),
            };
            string text = root.ToJsonString(new JsonSerializerOptions { Encoder = JavaScriptEncoder.UnsafeRelaxedJsonEscaping });
            return new NewThingFile(Write(part, scanId, builtMs, capturedMs, text), middle, hull, mass);
        }

        // --- the solid

        /// <summary>At most <see cref="MaxHullPoints"/> of the points, rounded to 1e-6 m: the farthest in as many directions, spread evenly.</summary>
        internal static Vector3[] Reduce(IReadOnlyList<Vector3> points)
        {
            var kept = new List<Vector3>();
            var seen = new HashSet<Vector3>();
            var directions = new List<Vector3> { Vector3.UnitX, -Vector3.UnitX, Vector3.UnitY, -Vector3.UnitY, Vector3.UnitZ, -Vector3.UnitZ };
            int rest = MaxHullPoints - directions.Count;
            for (int k = 0; k < rest; k++)
            {
                double z = 1 - (2 * k + 1) / (double)rest, r = Math.Sqrt(1 - z * z), angle = k * Math.PI * (3 - Math.Sqrt(5));
                directions.Add(new Vector3((float)(r * Math.Cos(angle)), (float)(r * Math.Sin(angle)), (float)z));
            }

            foreach (Vector3 d in directions)
            {
                float most = float.MinValue;
                Vector3 at = default;
                foreach (Vector3 p in points)
                {
                    float far = Vector3.Dot(p, d);
                    if (far > most) (most, at) = (far, p);
                }

                at = new Vector3(MathF.Round(at.X, 6), MathF.Round(at.Y, 6), MathF.Round(at.Z, 6));
                if (points.Count > 0 && seen.Add(at)) kept.Add(at);
            }

            if (kept.Count < 4 || Solid(kept.ToArray()).Volume < 1e-9) throw new FormatException("its hull has no volume");
            return kept.ToArray();
        }

        /// <summary>
        /// The convex hull's triangles with their outward normals. Every three points that have all others on one side give a face; one
        /// with more corners is cut once, into a fan. 64 points are 41 664 triples: a few milliseconds.
        /// </summary>
        internal static List<(int A, int B, int C, Vector3 Normal)> Faces(Vector3[] p)
        {
            var faces = new List<(int, int, int, Vector3)>();
            var done = new HashSet<(int, int, int)>();
            var flat = new List<int>();
            for (int i = 0; i < p.Length; i++)
            {
                for (int j = i + 1; j < p.Length; j++)
                {
                    for (int k = j + 1; k < p.Length; k++)
                    {
                        (double X, double Y, double Z) n = Cross(p[i], p[j], p[k]);
                        double length = Math.Sqrt(n.X * n.X + n.Y * n.Y + n.Z * n.Z);
                        if (length < 1e-10) continue; // on a line
                        n = (n.X / length, n.Y / length, n.Z / length);
                        bool above = false, below = false;
                        flat.Clear();
                        for (int q = 0; q < p.Length && !(above && below); q++)
                        {
                            double d = n.X * ((double)p[q].X - p[i].X) + n.Y * ((double)p[q].Y - p[i].Y) + n.Z * ((double)p[q].Z - p[i].Z);
                            if (d > FlatMetres) above = true;
                            else if (d < -FlatMetres) below = true;
                            else flat.Add(q);
                        }

                        if (above == below) continue; // through the body, or everything in one plane
                        var normal = new Vector3((float)n.X, (float)n.Y, (float)n.Z) * (above ? -1 : 1);
                        List<int> ring = Outline(p, flat, normal);
                        if (ring.Count < 3) continue;
                        var sorted = new List<int>(ring);
                        sorted.Sort();
                        if (!done.Add((sorted[0], sorted[1], sorted[2]))) continue;
                        for (int f = 1; f + 1 < ring.Count; f++) faces.Add((ring[0], ring[f], ring[f + 1], normal));
                    }
                }
            }

            return faces;
        }

        // The corners of the points of one plane, counter-clockwise seen from outside (Andrew's chain; points on an edge are left out).
        private static List<int> Outline(Vector3[] p, List<int> flat, Vector3 normal)
        {
            Vector3 u = Vector3.Normalize(Vector3.Cross(MathF.Abs(normal.X) < 0.9f ? Vector3.UnitX : Vector3.UnitY, normal)), v = Vector3.Cross(normal, u);
            var at = new List<(double X, double Y, int I)>();
            foreach (int i in flat) at.Add((Vector3.Dot(p[i] - p[flat[0]], u), Vector3.Dot(p[i] - p[flat[0]], v), i));
            at.Sort();
            var ring = new List<(double X, double Y, int I)>();
            for (int side = 0; side < 2; side++)
            {
                int from = ring.Count;
                foreach ((double X, double Y, int I) q in at)
                {
                    while (ring.Count > from + 1 && (ring[^1].X - ring[^2].X) * (q.Y - ring[^2].Y) - (ring[^1].Y - ring[^2].Y) * (q.X - ring[^2].X) <= 1e-11) ring.RemoveAt(ring.Count - 1);
                    ring.Add(q);
                }

                ring.RemoveAt(ring.Count - 1); // the other side begins with it
                at.Reverse();
            }

            return ring.ConvertAll(q => q.I);
        }

        internal static (double Volume, Vector3 Middle) Solid(Vector3[] p)
        {
            double volume = 0, x = 0, y = 0, z = 0;
            Vector3 o = p[0];
            foreach ((int a, int b, int c, _) in Faces(p))
            {
                Vector3 s = p[a] - o, t = p[b] - o, w = p[c] - o;
                double six = Vector3.Dot(s, Vector3.Cross(t, w));
                volume += six / 6;
                x += six / 24 * (s.X + t.X + w.X);
                y += six / 24 * (s.Y + t.Y + w.Y);
                z += six / 24 * (s.Z + t.Z + w.Z);
            }

            return volume > 0 ? (volume, o + new Vector3((float)(x / volume), (float)(y / volume), (float)(z / volume))) : (0, o);
        }

        private static (double, double, double) Cross(Vector3 o, Vector3 a, Vector3 b)
        {
            double ax = (double)a.X - o.X, ay = (double)a.Y - o.Y, az = (double)a.Z - o.Z, bx = (double)b.X - o.X, by = (double)b.Y - o.Y, bz = (double)b.Z - o.Z;
            return (ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx);
        }

        private static (Vector3, Vector3) Bounds(float[] p)
        {
            Vector3 min = new Vector3(float.MaxValue), max = new Vector3(float.MinValue);
            for (int k = 0; k < p.Length; k += 3)
            {
                var v = new Vector3(p[k], p[k + 1], p[k + 2]);
                min = Vector3.Min(min, v);
                max = Vector3.Max(max, v);
            }

            return (min, max);
        }

        private static JsonArray Json(Vector3 v) => new JsonArray(Math.Round(v.X, 6), Math.Round(v.Y, 6), Math.Round(v.Z, 6));

        // --- the file

        private static byte[] Write(ReconScanPart part, string scanId, long builtMs, long capturedMs, string manifest)
        {
            using var table = new MemoryStream();
            table.Write(new byte[ReconScanDecoder.HeaderBytes]);
            Text(table, scanId);
            Text(table, "base_link");
            Text(table, "");
            Text(table, part.Name);
            Text(table, part.Label);
            int record = (int)table.Length;
            table.Write(new byte[64]);

            byte[] text = Encoding.UTF8.GetBytes(manifest);
            int manifestAt = Blob(table, text), geometryAt = Blob(table, Geometry(part, out int geometryBytes));
            int textureAt = part.TexturePng != null ? Blob(table, part.TexturePng) : 0, classAt = part.ClassTexturePng != null ? Blob(table, part.ClassTexturePng) : 0;
            byte[] file = table.ToArray();

            Span<byte> h = file;
            Encoding.ASCII.GetBytes("TSCN").CopyTo(h);
            BinaryPrimitives.WriteUInt16LittleEndian(h[4..], ReconScanDecoder.Version);
            BinaryPrimitives.WriteUInt32LittleEndian(h[8..], (uint)file.Length);
            BinaryPrimitives.WriteUInt32LittleEndian(h[12..], 1);
            BinaryPrimitives.WriteUInt32LittleEndian(h[20..], (uint)manifestAt);
            BinaryPrimitives.WriteUInt32LittleEndian(h[24..], (uint)text.Length);
            BinaryPrimitives.WriteInt64LittleEndian(h[32..], builtMs);
            BinaryPrimitives.WriteInt64LittleEndian(h[40..], capturedMs);

            Span<byte> r = h.Slice(record, 64);
            r[0] = (byte)part.Tag;
            r[1] = (byte)((part.Optional ? 1 : 0) | (part.Classes != null ? 2 : 0) | (part.Unlit ? 4 : 0));
            r[2] = (byte)part.MaxMipLevels;
            BinaryPrimitives.WriteUInt32LittleEndian(r[4..], (uint)part.VertexCount);
            BinaryPrimitives.WriteUInt32LittleEndian(r[8..], (uint)part.IndexCount);
            float[] numbers = { part.BoundsMin.X, part.BoundsMin.Y, part.BoundsMin.Z, part.BoundsMax.X, part.BoundsMax.Y, part.BoundsMax.Z, part.TexelCompletedShare };
            for (int k = 0; k < numbers.Length; k++) BinaryPrimitives.WriteSingleLittleEndian(r[(12 + 4 * k)..], numbers[k]);
            int[] places = { geometryAt, geometryBytes, textureAt, part.TexturePng?.Length ?? 0, classAt, part.ClassTexturePng?.Length ?? 0 };
            for (int k = 0; k < places.Length; k++) BinaryPrimitives.WriteUInt32LittleEndian(r[(40 + 4 * k)..], (uint)places[k]);
            return file;
        }

        private static byte[] Geometry(ReconScanPart part, out int bytes)
        {
            var g = new byte[32 * part.VertexCount + (part.Classes?.Length ?? 0) + 4 * part.IndexCount];
            int at = 0;
            foreach (float[] list in new[] { part.Positions, part.Normals, part.Uvs })
            {
                foreach (float f in list)
                {
                    BinaryPrimitives.WriteSingleLittleEndian(g.AsSpan(at), f);
                    at += 4;
                }
            }

            part.Classes?.CopyTo(g, at);
            at += part.Classes?.Length ?? 0;
            foreach (int i in part.Indices)
            {
                BinaryPrimitives.WriteUInt32LittleEndian(g.AsSpan(at), (uint)i);
                at += 4;
            }

            bytes = at;
            return g;
        }

        private static int Blob(MemoryStream s, byte[] bytes)
        {
            while (s.Length % 16 != 0) s.WriteByte(0);
            int at = (int)s.Length;
            s.Write(bytes);
            return at;
        }

        private static void Text(MemoryStream s, string text)
        {
            byte[] bytes = Encoding.UTF8.GetBytes(text);
            if (bytes.Length > ushort.MaxValue) throw new FormatException("a name is too long");
            s.WriteByte((byte)bytes.Length);
            s.WriteByte((byte)(bytes.Length >> 8));
            s.Write(bytes);
        }

        public override string ToString() => string.Create(CultureInfo.InvariantCulture, $"{Bytes.Length} bytes, {Hull.Length} corners, {MassKg * 1000:0} g");
    }
}
