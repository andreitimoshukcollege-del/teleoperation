#nullable enable
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Text.Json;
using Teleop.RobotArm.World;

namespace Teleop.RobotHost.Live
{
    /// <summary>
    /// The movable things' collision pieces from the scan's manifest (docs/recon-scan-format.md), each as its corner points in the thing's
    /// own frame, and the table's upward normal: enough to say which thing stands on which. The simulation has the whole physics.
    /// </summary>
    public sealed class ThingShapes
    {
        /// <summary>A thing's lowest point this near above or below another's top stands on it.</summary>
        public const float TouchMetres = 0.006f;

        private Vector3[][][] _pieces; // by the thing's index in the scene (added things after them), then piece, then point
        private readonly Vector3 _u, _v;
        private float[] _low;
        private float[] _angles;

        private ThingShapes(Vector3 up, Vector3[][][] pieces)
        {
            Up = up;
            _pieces = pieces;
            _u = Vector3.Normalize(Vector3.Cross(MathF.Abs(up.X) < 0.9f ? Vector3.UnitX : Vector3.UnitY, up));
            _v = Vector3.Cross(up, _u);
            _low = new float[pieces.Length];
            int most = 0;
            foreach (Vector3[][] thing in pieces)
            {
                foreach (Vector3[] piece in thing) most = Math.Max(most, piece.Length);
            }

            _angles = new float[most];
        }

        public Vector3 Up { get; }

        /// <summary>The pieces of the thing at <paramref name="index"/>: a new one, or another shape of one that is there.</summary>
        public void Set(int index, Vector3[][] pieces)
        {
            int had = _pieces.Length;
            if (index >= had)
            {
                Array.Resize(ref _pieces, index + 1);
                for (int i = had; i <= index; i++) _pieces[i] = Array.Empty<Vector3[]>();
                _low = new float[_pieces.Length];
            }

            _pieces[index] = pieces;
            foreach (Vector3[] piece in pieces)
            {
                if (piece.Length > _angles.Length) _angles = new float[piece.Length];
            }
        }

        /// <summary>Throws <see cref="FormatException"/> when a movable thing's pieces are not boxes and hulls.</summary>
        public static ThingShapes Read(string manifestJson, WorldScene scene)
        {
            using JsonDocument document = JsonDocument.Parse(manifestJson);
            try
            {
                JsonElement root = document.RootElement;
                Vector3 up = Vector3.Normalize(Vector(root.GetProperty("physics").GetProperty("table").GetProperty("normal")));
                JsonElement metas = root.GetProperty("part_meta");
                var pieces = new Vector3[scene.Objects.Length][][];
                for (int i = 0; i < pieces.Length; i++)
                {
                    var list = new List<Vector3[]>();
                    foreach (JsonElement piece in metas.GetProperty(scene.Objects[i].Name).GetProperty("physics").GetProperty("pieces").EnumerateArray())
                    {
                        list.Add(piece.TryGetProperty("box", out JsonElement box) ? Corners(box) : Points(piece.GetProperty("hull")));
                    }

                    pieces[i] = list.ToArray();
                }

                return new ThingShapes(up, pieces);
            }
            catch (Exception e) when (e is KeyNotFoundException or InvalidOperationException or FormatException)
            {
                throw new FormatException($"the scan's collision pieces cannot be read: {e.Message}", e);
            }
        }

        /// <summary>
        /// For every thing the index of the one it stands on, or -1 (the table, the air, or away): the one with a piece under the thing's
        /// middle whose top is within <see cref="TouchMetres"/> of the thing's lowest point, the nearest if there are several.
        /// </summary>
        public void FindSupports(ReadOnlySpan<Vector3> positions, ReadOnlySpan<Quaternion> turns, ReadOnlySpan<bool> present, Span<int> standsOn)
        {
            for (int i = 0; i < _pieces.Length; i++)
            {
                standsOn[i] = -1;
                _low[i] = float.MaxValue;
                foreach (Vector3[] piece in _pieces[i])
                {
                    foreach (Vector3 p in piece) _low[i] = MathF.Min(_low[i], Vector3.Dot(Up, Vector3.Transform(p, turns[i]) + positions[i]));
                }
            }

            Span<float> nearest = stackalloc float[_pieces.Length];
            nearest.Fill(TouchMetres);
            for (int under = 0; under < _pieces.Length; under++)
            {
                if (!present[under]) continue;
                foreach (Vector3[] piece in _pieces[under])
                {
                    float top = float.MinValue;
                    foreach (Vector3 p in piece) top = MathF.Max(top, Vector3.Dot(Up, Vector3.Transform(p, turns[under]) + positions[under]));
                    for (int i = 0; i < _pieces.Length; i++)
                    {
                        float gap = MathF.Abs(_low[i] - top);
                        if (i == under || !present[i] || gap > nearest[i] || _low[i] <= _low[under]) continue;
                        if (!IsUnder(piece, positions[under], turns[under], positions[i])) continue;
                        nearest[i] = gap;
                        standsOn[i] = under;
                    }
                }
            }
        }

        // Seen from above, the middle is inside the piece when the piece's points leave no gap of half a turn around it.
        private bool IsUnder(Vector3[] piece, Vector3 position, Quaternion turn, Vector3 middle)
        {
            Span<float> angles = _angles.AsSpan(0, piece.Length);
            for (int k = 0; k < piece.Length; k++)
            {
                Vector3 d = Vector3.Transform(piece[k], turn) + position - middle;
                angles[k] = MathF.Atan2(Vector3.Dot(d, _v), Vector3.Dot(d, _u));
            }

            angles.Sort();
            float gap = angles[0] + 2 * MathF.PI - angles[^1];
            for (int k = 1; k < angles.Length; k++) gap = MathF.Max(gap, angles[k] - angles[k - 1]);
            return gap <= MathF.PI;
        }

        private static Vector3[] Corners(JsonElement box)
        {
            Vector3 center = Vector(box.GetProperty("center")), half = Vector(box.GetProperty("half"));
            JsonElement axes = box.GetProperty("axes");
            Vector3 x = Vector(axes[0]) * half.X, y = Vector(axes[1]) * half.Y, z = Vector(axes[2]) * half.Z;
            var corners = new Vector3[8];
            for (int k = 0; k < 8; k++) corners[k] = center + ((k & 1) != 0 ? x : -x) + ((k & 2) != 0 ? y : -y) + ((k & 4) != 0 ? z : -z);
            return corners;
        }

        private static Vector3[] Points(JsonElement hull)
        {
            var points = new Vector3[hull.GetArrayLength()];
            if (points.Length < 4) throw new FormatException("a hull has fewer than 4 points");
            for (int k = 0; k < points.Length; k++) points[k] = Vector(hull[k]);
            return points;
        }

        private static Vector3 Vector(JsonElement a)
        {
            if (a.GetArrayLength() != 3) throw new FormatException("a point is not 3 numbers");
            return new Vector3((float)a[0].GetDouble(), (float)a[1].GetDouble(), (float)a[2].GetDouble());
        }
    }
}
