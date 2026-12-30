#nullable enable
using System;
using System.Buffers.Binary;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Numerics;
using System.Text;

namespace Teleop.RobotHost.Live
{
    /// <summary>
    /// The picture for a new thing's hull (docs/adr/0041 section 11) from the points the live scan saw of it and their colours: every
    /// texel takes the colour of the nearest point, so a side no camera saw has the colour of the nearest side that one did. And the
    /// small PNG it is stored as (8-bit RGB, no filter).
    /// </summary>
    internal static class PointColours
    {
        /// <summary>The picture's width and height. A hull of 64 corners has 124 triangles at most, which leaves 5 x 5 texels for each.</summary>
        public const int Size = 64;

        /// <summary>
        /// One square of the picture for each triangle of <paramref name="positions"/> (nine numbers a triangle, no corner shared).
        /// The whole square is filled, so a texel at a triangle's edge has no strange neighbour. v = 0 is the bottom row.
        /// </summary>
        public static (float[] Uvs, byte[] Png) Paint(float[] positions, IReadOnlyList<Vector3> points, byte[] colours)
        {
            int triangles = positions.Length / 9, across = Math.Max(1, (int)Math.Ceiling(Math.Sqrt(triangles))), cell = Size / across;
            if (cell < 2) throw new FormatException($"{triangles} triangles are too many for its picture");
            var uvs = new float[2 * 3 * triangles];
            var rgb = new byte[3 * Size * Size];
            for (int t = 0; t < triangles; t++)
            {
                Vector3 a = Corner(positions, 3 * t), b = Corner(positions, 3 * t + 1), c = Corner(positions, 3 * t + 2);
                int left = t % across * cell, top = t / across * cell;
                for (int k = 0; k < 3; k++)
                {
                    // The corners lie in the middle of the square's outer texels.
                    uvs[2 * (3 * t + k)] = (left + 0.5f + (k == 1 ? cell - 1 : 0)) / Size;
                    uvs[2 * (3 * t + k) + 1] = 1f - (top + 0.5f + (k == 2 ? cell - 1 : 0)) / Size;
                }

                for (int y = 0; y < cell; y++)
                {
                    for (int x = 0; x < cell; x++)
                    {
                        Vector3 at = a + (b - a) * (x / (float)(cell - 1)) + (c - a) * (y / (float)(cell - 1));
                        int nearest = 0;
                        float least = float.MaxValue;
                        for (int p = 0; p < points.Count; p++)
                        {
                            float far = Vector3.DistanceSquared(points[p], at);
                            if (far < least) (least, nearest) = (far, p);
                        }

                        Array.Copy(colours, 3 * nearest, rgb, 3 * ((top + y) * Size + left + x), 3);
                    }
                }
            }

            return (uvs, Png(rgb, Size, Size));
        }

        /// <summary>A picture of one colour.</summary>
        public static byte[] Plain(byte red, byte green, byte blue)
        {
            var rgb = new byte[3 * 4 * 4];
            for (int k = 0; k < rgb.Length; k += 3) (rgb[k], rgb[k + 1], rgb[k + 2]) = (red, green, blue);
            return Png(rgb, 4, 4);
        }

        private static Vector3 Corner(float[] p, int k) => new Vector3(p[3 * k], p[3 * k + 1], p[3 * k + 2]);

        private static byte[] Png(byte[] rgb, int width, int height)
        {
            using var png = new MemoryStream();
            png.Write(new byte[] { 0x89, (byte)'P', (byte)'N', (byte)'G', 13, 10, 26, 10 });
            var head = new byte[13];
            BinaryPrimitives.WriteInt32BigEndian(head, width);
            BinaryPrimitives.WriteInt32BigEndian(head.AsSpan(4), height);
            (head[8], head[9]) = (8, 2); // 8 bits a channel, RGB
            Chunk(png, "IHDR", head);
            using var packed = new MemoryStream();
            using (var z = new ZLibStream(packed, CompressionLevel.Optimal, true))
            {
                for (int y = 0; y < height; y++)
                {
                    z.WriteByte(0); // no filter
                    z.Write(rgb, 3 * width * y, 3 * width);
                }
            }

            Chunk(png, "IDAT", packed.ToArray());
            Chunk(png, "IEND", Array.Empty<byte>());
            return png.ToArray();
        }

        private static void Chunk(MemoryStream png, string name, byte[] data)
        {
            var bytes = new byte[4 + data.Length];
            Encoding.ASCII.GetBytes(name).CopyTo(bytes, 0);
            data.CopyTo(bytes, 4);
            Span<byte> number = stackalloc byte[4];
            BinaryPrimitives.WriteInt32BigEndian(number, data.Length);
            png.Write(number);
            png.Write(bytes);
            uint crc = uint.MaxValue;
            foreach (byte b in bytes)
            {
                crc ^= b;
                for (int k = 0; k < 8; k++) crc = (crc & 1) != 0 ? 0xEDB88320u ^ (crc >> 1) : crc >> 1;
            }

            BinaryPrimitives.WriteUInt32BigEndian(number, ~crc);
            png.Write(number);
        }
    }
}
