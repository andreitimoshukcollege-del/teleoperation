using System;
using System.Collections.Generic;
using System.Numerics;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.World
{
    /// <summary>
    /// A convex collision piece by its corner points, and whether two of them are nearer than so much (Gilbert, Johnson and Keerthi's
    /// distance). For <see cref="ScanReach"/>; the arm's own checks are <c>ArmCollision</c>'s.
    /// </summary>
    internal sealed class ConvexPiece
    {
        private readonly Vector3[] _points;
        private readonly Vector3 _min, _max;

        /// <summary>A box's three axes, or null for a hull of points.</summary>
        private readonly Vector3[]? _axes;

        public ConvexPiece(Vector3[] points, Vector3[]? boxAxes = null)
        {
            _points = points;
            _axes = boxAxes;
            _min = _max = points[0];
            foreach (Vector3 p in points)
            {
                _min = Vector3.Min(_min, p);
                _max = Vector3.Max(_max, p);
            }
        }

        public static ConvexPiece Box(Vector3 center, Vector3 x, Vector3 y, Vector3 z, Vector3 half)
        {
            var points = new Vector3[8];
            for (int i = 0; i < 8; i++)
            {
                points[i] = center + x * ((i & 1) == 0 ? -half.X : half.X) + y * ((i & 2) == 0 ? -half.Y : half.Y) + z * ((i & 4) == 0 ? -half.Z : half.Z);
            }

            return new ConvexPiece(points, new[] { x, y, z });
        }

        public IReadOnlyList<Vector3> Points => _points;

        public ConvexPiece Moved(Vector3 by)
        {
            var points = new Vector3[_points.Length];
            for (int i = 0; i < points.Length; i++) points[i] = _points[i] + by;
            return new ConvexPiece(points, _axes);
        }

        /// <summary>The outward normals of its faces; a box gives one for each pair of its sides.</summary>
        public List<Vector3> FaceNormals()
        {
            if (_axes != null) return new List<Vector3>(_axes);
            const float flat = 1e-5f;
            var all = new List<Vector3>();
            for (int i = 0; i < _points.Length; i++)
            {
                for (int j = i + 1; j < _points.Length; j++)
                {
                    for (int k = j + 1; k < _points.Length; k++)
                    {
                        Vector3 n = Vector3.Cross(_points[j] - _points[i], _points[k] - _points[i]);
                        float length = n.Length();
                        if (length < 1e-9f) continue;
                        n /= length;
                        bool above = false, below = false;
                        foreach (Vector3 p in _points)
                        {
                            float h = Vector3.Dot(p - _points[i], n);
                            above |= h > flat;
                            below |= h < -flat;
                        }

                        if (above == below) continue; // not a face, or no volume
                        if (above) n = -n;
                        if (!all.Exists(m => Vector3.Dot(m, n) > 0.99999f)) all.Add(n);
                    }
                }
            }

            return all;
        }

        public static bool AnyNearer(List<ConvexPiece> a, List<ConvexPiece> b, float margin)
        {
            foreach (ConvexPiece p in a)
            {
                foreach (ConvexPiece q in b)
                {
                    if (Nearer(p, q, margin)) return true;
                }
            }

            return false;
        }

        /// <summary>Whether two pieces are nearer than <paramref name="margin"/> (m, not negative) to each other; 0: they overlap.</summary>
        public static bool Nearer(ConvexPiece a, ConvexPiece b, float margin)
        {
            var m = new Vector3(margin);
            Vector3 low = Vector3.Max(a._min - m, b._min), high = Vector3.Min(a._max + m, b._max);
            if (low.X > high.X || low.Y > high.Y || low.Z > high.Z) return false;
            const float touching = 1e-5f;
            float near = Math.Max(margin, touching);
            Span<Vector3> s = stackalloc Vector3[4];
            int n = 1;
            s[0] = a._points[0] - b._points[0];
            Vector3 v = s[0];
            for (int round = 0; round < 48; round++)
            {
                float far = v.Length();
                if (far < near) return true; // some two points of theirs are this near
                Vector3 w = a.Furthest(-v) - b.Furthest(v);
                float least = Vector3.Dot(v, w) / far; // a plane across v keeps them at least this far apart
                if (least >= near) return false;
                if (far - least < 1e-6f) return false;
                s[n++] = w;
                v = Nearest(s, ref n);
                if (n == 4) return true; // the origin is inside
            }

            return v.Length() < near;
        }

        private Vector3 Furthest(Vector3 along)
        {
            Vector3 best = _points[0];
            float most = Vector3.Dot(best, along);
            for (int i = 1; i < _points.Length; i++)
            {
                float d = Vector3.Dot(_points[i], along);
                if (d <= most) continue;
                most = d;
                best = _points[i];
            }

            return best;
        }

        /// <summary>The point of the simplex nearest to the origin; leaves only the corners that carry it (all four: the origin is inside).</summary>
        private static Vector3 Nearest(Span<Vector3> s, ref int n)
        {
            Vector3 best = default;
            float least = float.PositiveInfinity;
            int keep = 0;
            for (int set = 1; set < 1 << n; set++)
            {
                if (!Foot(s, n, set, out Vector3 foot)) continue;
                float d = foot.LengthSquared();
                if (d >= least) continue;
                least = d;
                best = foot;
                keep = set;
            }

            int kept = 0;
            for (int i = 0; i < n; i++)
            {
                if ((keep & (1 << i)) != 0) s[kept++] = s[i];
            }

            n = kept;
            return best;
        }

        /// <summary>The foot of the origin on the flat through the corners in <paramref name="set"/>, when it lies between them.</summary>
        private static bool Foot(Span<Vector3> s, int n, int set, out Vector3 foot)
        {
            Span<Vector3> p = stackalloc Vector3[4];
            int k = 0;
            for (int i = 0; i < n; i++)
            {
                if ((set & (1 << i)) != 0) p[k++] = s[i];
            }

            foot = p[0];
            if (k == 1) return true;
            Vector3 a = p[1] - p[0], b = k > 2 ? p[2] - p[0] : default;
            if (k == 2)
            {
                float t = -Vector3.Dot(p[0], a) / a.LengthSquared();
                foot = p[0] + a * t;
                return t > 0 && t < 1;
            }

            if (k == 3)
            {
                float aa = Vector3.Dot(a, a), ab = Vector3.Dot(a, b), bb = Vector3.Dot(b, b), pa = -Vector3.Dot(p[0], a), pb = -Vector3.Dot(p[0], b);
                float det = aa * bb - ab * ab;
                if (!(det > 1e-7f * aa * bb)) return false; // a line: its edges are tried on their own
                float u = (pa * bb - pb * ab) / det, v = (pb * aa - pa * ab) / det;
                foot = p[0] + a * u + b * v;
                return u > 0 && v > 0 && u + v < 1;
            }

            Vector3 c = p[3] - p[0];
            float volume = Vector3.Dot(a, Vector3.Cross(b, c));
            if (!(Math.Abs(volume) > 1e-6f * a.Length() * b.Length() * c.Length())) return false;
            float x = -Vector3.Dot(p[0], Vector3.Cross(b, c)) / volume, y = -Vector3.Dot(a, Vector3.Cross(p[0], c)) / volume,
                z = -Vector3.Dot(a, Vector3.Cross(b, p[0])) / volume;
            foot = default;
            return x > 0 && y > 0 && z > 0 && x + y + z < 1;
        }
    }
}
