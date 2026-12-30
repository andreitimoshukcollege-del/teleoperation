using System;
using System.Collections.Generic;
using System.Numerics;
using Teleop.Core.Reconstruction;
using Teleop.RobotArm.Collision;
using Teleop.RobotArm.Kinematics;
using Teleop.RobotArm.Types;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.World
{
    /// <summary>Whether the arm can push a thing of the scan, or what is in the way.</summary>
    public enum ReachAnswer : byte
    {
        /// <summary>It can.</summary>
        Reachable = 0,

        /// <summary>No joints put the fingers beside it.</summary>
        OutOfReach = 1,

        /// <summary>The arm would touch the robot's own body.</summary>
        OwnChassis = 2,

        /// <summary>The arm would be too near the floor.</summary>
        Floor = 3,

        /// <summary>Something else stands where the arm has to be.</summary>
        Neighbour = 4,
    }

    /// <summary>A thing of the scan by its place in the file's table of parts, from 0 (its id in the world's frames is one more).</summary>
    public readonly struct ReachOfThing
    {
        public readonly int Index;
        public readonly ReachAnswer Answer;

        public ReachOfThing(int index, ReachAnswer answer)
        {
            Index = index;
            Answer = answer;
        }
    }

    /// <summary>
    /// Which things of a scan the JetRover's arm can push at all, before anybody tries (docs/adr/0041; docs/metrics.md, "pushable
    /// things"). A push is what an operator's hand does: over the table, down beside the thing, against it from one of its sides, and back,
    /// with the fingers closed and the hand making up for what the arm's own weight bends. It must be within reach, clear of the robot's own body and the floor by the app's own check
    /// (<see cref="ArmCollision"/>), and clear of all that stands on the table, everything where the scan has it.
    /// <para>The rules and numbers are those of the plan the simulation's checks drive by (<c>robot/isaac/scan_chain_plan.py</c>). The
    /// shapes are the manifest's <c>physics</c> blocks (docs/recon-scan-format.md).</para>
    /// <para>A pure function, but up to half a second of a PC's work: once for a scan, never in a frame.</para>
    /// </summary>
    public sealed class ScanReach
    {
        // The plan's own numbers, m and rad.
        private const float Clear = 0.006f, Lift = 0.05f, Back = 0.03f, Withdraw = 0.04f;
        private const double PushSpeed = 0.045, WaySpeed = 0.2, YawSpeed = 1.0, WristSpeed = 1.5, Tick = 1 / 12.0;
        private const float RangeSpare = 0.02f, ShortestRadius = 0.02f, StraightestElbow = 0.9995f;
        private const float LowestWrist = -0.05f; // m, the app's own: ClutchMinHeightMeters in jetrover_connection.json
        private static readonly float[] On = { 0.055f, 0.04f };
        private static readonly float[] Pitches = { -60, -45, -75, -90, -30, -15 };
        private static readonly (float Height, bool Level)[] Travels = { (0.24f, false), (0.24f, true), (0.20f, true), (0.28f, false) };

        /// <summary>The middle of the closed fingers' pads, and the fingers themselves, in the gripper's frame.</summary>
        private static readonly Vector3 Pads = new Vector3(0.14764f, -0.00029f, 0.00286f);

        private static readonly (Vector3 Center, Vector3 Half)[] ClosedFingers =
        {
            (new Vector3(0.147724f, 0.005848f, 0.002667f), new Vector3(0.029996f, 0.011332f, 0.00739f) / 2),
            (new Vector3(0.147565f, -0.006419f, 0.003051f), new Vector3(0.029787f, 0.011285f, 0.007074f) / 2),
        };

        /// <summary>What the links weigh (kg) and where, in their own frames: robot/jetrover/urdf/jetrover.urdf, the fingers with the gripper.</summary>
        private static readonly (ArmLink Link, float Mass, Vector3 At)[] Weights =
        {
            (ArmLink.Turntable, 0.15f, new Vector3(-0.0001f, -0.000649f, 0.0193319f)), (ArmLink.Proximal, 0.12f, new Vector3(0.0622311f, -0.0002f, 0.0006482f)),
            (ArmLink.Distal, 0.12f, new Vector3(0.0612046f, -0.0005992f, 0f)), (ArmLink.Wrist, 0.1f, new Vector3(0.0474568f, 0.000509f, 0.0196866f)),
            (ArmLink.Gripper, 0.12f, new Vector3(0.0818374f, -0.0038871f, -0.0106456f)), (ArmLink.Gripper, 0.02f, new Vector3(0.1476445f, -0.0002855f, 0.002859f)),
        };

        private const float Gravity = 9.81f, Stiffness = 50.4533f; // m/s^2; Nm/rad, a servo holding its place, as in the simulation

        /// <summary>The model's own two boxes for the open fingers, which the closed ones stand in for.</summary>
        private const string FingerA = "gripper.1", FingerB = "gripper.2";

        private readonly RobotArmProfile _profile;
        private readonly ArmCollisionModel _model;
        private readonly ArmPose _start;
        private readonly Vector3 _up;
        private readonly float _d;
        private readonly List<Thing> _things = new List<Thing>();
        private readonly List<ConvexPiece> _fixed = new List<ConvexPiece>();
        private readonly List<ConvexPiece> _slab = new List<ConvexPiece>();

        private sealed class Thing
        {
            public int Index;
            public Vector3 Mass;
            public List<ConvexPiece> Pieces = new List<ConvexPiece>();
        }

        /// <summary>
        /// The answer for every movable thing of a scan, in the file's order; none when the scan has no physics blocks or the arm no
        /// collision model. <paramref name="start"/>: where the arm stands before.
        /// </summary>
        /// <exception cref="FormatException">The manifest is broken.</exception>
        public static ReachOfThing[] Of(ReconScan scan, in RobotArmProfile profile, ArmPose? start = null) =>
            Of((scan ?? throw new ArgumentNullException(nameof(scan))).ManifestJson, scan.Parts, profile, start ?? StartOf(scan));

        /// <summary>The same from the manifest and the parts it speaks of.</summary>
        public static ReachOfThing[] Of(string manifestJson, IReadOnlyList<ReconScanPart> parts, in RobotArmProfile profile, in ArmPose start)
        {
            if (profile.Collision == null || !(SmallJson.Parse(manifestJson) is Dictionary<string, object?> manifest) ||
                !(Member(manifest, "physics") is Dictionary<string, object?> physics)) return Array.Empty<ReachOfThing>();
            var reach = new ScanReach(manifest, physics, parts, profile, start);
            var answers = new ReachOfThing[reach._things.Count];
            for (int i = 0; i < answers.Length; i++) answers[i] = new ReachOfThing(reach._things[i].Index, reach.Judge(i));
            return answers;
        }

        /// <summary>Where the arm stood when the scan was taken, as the simulation starts it; the model's own pose where the file doesn't say.</summary>
        public static ArmPose StartOf(ReconScan scan)
        {
            ArmPose home = JetRoverCollisionModel.Instance.Home;
            Span<float> q = stackalloc float[] { home.BaseYaw, home.Proximal, home.Distal, home.Wrist, home.Roll };
            if (SmallJson.Parse(scan.ManifestJson) is Dictionary<string, object?> m && Member(m, "check_points") is List<object?> points && points.Count > 0 &&
                points[0] is Dictionary<string, object?> first && Member(first, "joints_rad") is Dictionary<string, object?> joints)
            {
                for (int i = 0; i < q.Length; i++)
                {
                    if (!(Member(joints, (i + 1).ToString(System.Globalization.CultureInfo.InvariantCulture)) is double angle) || double.IsNaN(angle) || double.IsInfinity(angle)) continue;
                    q[i] = (float)angle + (scan.JointForMotor(i + 1)?.OffsetDegrees ?? 0f) * MathF.PI / 180f;
                }
            }

            return new ArmPose(q[0], q[1], q[2], q[3], q[4]);
        }

        private ScanReach(Dictionary<string, object?> manifest, Dictionary<string, object?> physics, IReadOnlyList<ReconScanPart> parts, in RobotArmProfile profile, in ArmPose start)
        {
            _profile = profile;
            _model = profile.Collision!;
            var solver = new ArmSolver();
            solver.Reset(profile, start); // into the joints' ranges
            _start = solver.LastPose;
            var table = Member(physics, "table") as Dictionary<string, object?> ?? throw new FormatException("the scan's physics has no table");
            Vector3 normal = Point(Member(table, "normal"));
            if (!(normal.Length() > 0.5f)) throw new FormatException("the table has no normal");
            _up = Vector3.Normalize(normal);
            _d = (float)Number(Member(table, "d"));
            Pieces(Member(table, "pieces"), Vector3.Zero, _slab);
            var metas = Member(manifest, "part_meta") as Dictionary<string, object?>;
            for (int i = 0; metas != null && i < parts.Count; i++)
            {
                if (!(Member(metas, parts[i].Name) is Dictionary<string, object?> meta) || !(Member(meta, "physics") is Dictionary<string, object?> block)) continue;
                Vector3 middle = (parts[i].BoundsMin + parts[i].BoundsMax) / 2;
                if (!(Member(block, "movable") is true))
                {
                    Pieces(Member(block, "pieces"), middle, _fixed);
                    continue;
                }

                if (Member(block, "start") is List<object?> shift) middle += Point(shift);
                var thing = new Thing { Index = i, Mass = middle + Point(Member(block, "com")) };
                Pieces(Member(block, "pieces"), middle, thing.Pieces);
                if (thing.Pieces.Count > 0) _things.Add(thing);
            }
        }

        private static object? Member(Dictionary<string, object?> of, string name) => of.TryGetValue(name, out object? value) ? value : null;

        private static double Number(object? value) => value is double d && !double.IsNaN(d) && !double.IsInfinity(d) ? d : throw new FormatException("a number expected in the scan's physics");

        private static Vector3 Point(object? value) => value is List<object?> l && l.Count == 3
            ? new Vector3((float)Number(l[0]), (float)Number(l[1]), (float)Number(l[2]))
            : throw new FormatException("three numbers expected in the scan's physics");

        private static void Pieces(object? value, Vector3 at, List<ConvexPiece> into)
        {
            if (!(value is List<object?> pieces)) throw new FormatException("a list of pieces expected in the scan's physics");
            foreach (object? one in pieces)
            {
                if (!(one is Dictionary<string, object?> piece)) throw new FormatException("a piece expected in the scan's physics");
                if (Member(piece, "box") is Dictionary<string, object?> box)
                {
                    if (!(Member(box, "axes") is List<object?> axes) || axes.Count != 3) throw new FormatException("a box without its three axes");
                    into.Add(ConvexPiece.Box(at + Point(Member(box, "center")), Point(axes[0]), Point(axes[1]), Point(axes[2]), Point(Member(box, "half"))));
                    continue;
                }

                if (!(Member(piece, "hull") is List<object?> hull) || hull.Count < 4) throw new FormatException("a piece is neither a box nor a hull");
                var points = new Vector3[hull.Count];
                for (int i = 0; i < points.Length; i++) points[i] = at + Point(hull[i]);
                into.Add(new ConvexPiece(points));
            }
        }

        // --- one thing ---

        /// <summary>What stopped the tries that got furthest, and most of those.</summary>
        private struct Tally
        {
            private int _stage, _reach, _chassis, _floor, _neighbour;

            public void Add(int stage, ReachAnswer why)
            {
                if (stage < _stage) return;
                if (stage > _stage) this = new Tally { _stage = stage };
                if (why == ReachAnswer.OutOfReach) _reach++;
                else if (why == ReachAnswer.OwnChassis) _chassis++;
                else if (why == ReachAnswer.Floor) _floor++;
                else _neighbour++;
            }

            public ReachAnswer Most()
            {
                int most = Math.Max(Math.Max(_reach, _chassis), Math.Max(_floor, _neighbour));
                return most == _reach ? ReachAnswer.OutOfReach : most == _chassis ? ReachAnswer.OwnChassis : most == _floor ? ReachAnswer.Floor : ReachAnswer.Neighbour;
            }
        }

        private readonly struct Side
        {
            public readonly Vector3 Way; // the push goes along it
            public readonly bool Flat, Alone, PastTheFixed;

            public Side(Vector3 way, bool flat, bool alone, bool pastTheFixed)
            {
                Way = way;
                Flat = flat;
                Alone = alone;
                PastTheFixed = pastTheFixed;
            }
        }

        private ReachAnswer Judge(int index)
        {
            Thing thing = _things[index];
            var rest = new List<ConvexPiece>();
            for (int i = 0; i < _things.Count; i++)
            {
                if (i != index) rest.AddRange(_things[i].Pieces);
            }

            rest.AddRange(_fixed);
            rest.AddRange(_slab);
            float low = float.PositiveInfinity, high = float.NegativeInfinity;
            foreach (ConvexPiece piece in thing.Pieces)
            {
                foreach (Vector3 p in piece.Points)
                {
                    float h = Vector3.Dot(p, _up) + _d;
                    low = Math.Min(low, h);
                    high = Math.Max(high, h);
                }
            }

            List<Side> sides = Sides(thing, rest);
            List<float> heights = Heights(high - low);
            var tally = new Tally();
            var rolls = new List<float>();
            foreach (float on in On)
            {
                foreach (bool alone in new[] { true, false })
                {
                    foreach (float up in heights)
                    {
                        foreach (Side side in sides)
                        {
                            if (side.Alone != alone) continue;
                            Vector3 foot = thing.Mass + _up * (low + up - (Vector3.Dot(thing.Mass, _up) + _d));
                            float near = float.PositiveInfinity;
                            foreach (ConvexPiece piece in thing.Pieces)
                            {
                                foreach (Vector3 p in piece.Points) near = Math.Min(near, Vector3.Dot(p, side.Way));
                            }

                            Vector3 touch = foot + side.Way * (near - Vector3.Dot(foot, side.Way));
                            foreach (float degrees in Pitches)
                            {
                                float pitch = degrees * MathF.PI / 180f;
                                Rolls(side, touch, pitch, rolls);
                                foreach (float roll in rolls)
                                {
                                    if (Try(thing, side, touch, pitch, roll, on, rest, ref tally)) return ReachAnswer.Reachable;
                                }
                            }
                        }
                    }
                }
            }

            return tally.Most();
        }

        private static List<float> Heights(float tall)
        {
            var all = new List<float>();
            void Add(float h)
            {
                if (!all.Contains(h)) all.Add(h);
            }

            foreach (float share in new[] { 0.5f, 0.3f, 0.75f }) Add(Math.Max(share * tall, 0.012f));
            if (tall >= 0.03f) return all;
            Add(0.018f);
            Add(0.024f);
            return all;
        }

        /// <summary>The level ways to push it: into each upright flat side first, then all round.</summary>
        private List<Side> Sides(Thing thing, List<ConvexPiece> rest)
        {
            var ways = new List<(Vector3 Way, bool Flat)>();
            foreach (ConvexPiece piece in thing.Pieces)
            {
                foreach (Vector3 face in piece.FaceNormals())
                {
                    for (int sign = 1; sign >= -1; sign -= 2)
                    {
                        Vector3 u = face * sign;
                        if (MathF.Abs(Vector3.Dot(u, _up)) >= 0.2f) continue;
                        u = Vector3.Normalize(u - _up * Vector3.Dot(u, _up));
                        if (!ways.Exists(w => Vector3.Dot(w.Way, u) >= 0.996f)) ways.Add((u, true));
                    }
                }
            }

            for (int t = 0; t < 16; t++)
            {
                var u = new Vector3(MathF.Cos(t * MathF.PI / 8), MathF.Sin(t * MathF.PI / 8), 0);
                ways.Add((Vector3.Normalize(u - _up * Vector3.Dot(u, _up)), false));
            }

            var sides = new List<Side>();
            foreach ((Vector3 way, bool flat) in ways)
            {
                var moved = new List<ConvexPiece>();
                foreach (float by in new[] { 0.02f, 0.05f })
                {
                    foreach (ConvexPiece piece in thing.Pieces) moved.Add(piece.Moved(way * by + _up * 0.006f));
                }

                sides.Add(new Side(way, flat, !ConvexPiece.AnyNearer(moved, rest, 0.003f), !ConvexPiece.AnyNearer(moved, _fixed, 0.003f)));
            }

            return sides;
        }

        /// <summary>The gripper's rolls to try: both fingers against a flat side at once, or any quarter turn; at most 90 degrees, as in the app.</summary>
        private static void Rolls(in Side side, Vector3 touch, float pitch, List<float> rolls)
        {
            const float most = MathF.PI / 2;
            rolls.Clear();
            if (!side.Flat)
            {
                rolls.Add(0);
                rolls.Add(most);
                rolls.Add(-most);
                return;
            }

            float yaw = MathF.Atan2(touch.Y, touch.X);
            var left = new Vector3(-MathF.Sin(yaw), MathF.Cos(yaw), 0);
            var ahead = new Vector3(MathF.Cos(yaw) * MathF.Cos(pitch), MathF.Sin(yaw) * MathF.Cos(pitch), MathF.Sin(pitch));
            float square = MathF.Atan2(-Vector3.Dot(left, side.Way), Vector3.Dot(Vector3.Cross(ahead, left), side.Way));
            float other = square - (square < 0 ? -MathF.PI : MathF.PI);
            if (MathF.Abs(square) <= most) rolls.Add(square);
            if (MathF.Abs(other) <= most) rolls.Add(other);
        }

        private bool Try(Thing thing, in Side side, Vector3 touch, float pitch, float roll, float on, List<ConvexPiece> rest, ref Tally tally)
        {
            Vector3 from = touch - side.Way * Back, to = touch + side.Way * on, lift = _up * Lift, off = to - side.Way * Withdraw;
            if (!Joints(from + lift, pitch, roll, out ArmPose above) || !Joints(from, pitch, roll, out _) || !Joints(to, pitch, roll, out _) ||
                !Joints(off, pitch, roll, out ArmPose withdrawn) || !Joints(off + lift, pitch, roll, out ArmPose raised)) return false;
            // Where the arm is, and what it has to be told for that.
            Span<ArmPose> real = stackalloc ArmPose[5], line = stackalloc ArmPose[5];
            for (int k = 0; k < line.Length; k++)
            {
                if (!Joints(from + (to - from) * (k / 4f), pitch, roll, out real[k])) return false;
                line[k] = Bent(real[k], 1);
            }

            above = Bent(above, 1);
            withdrawn = Bent(withdrawn, 1);
            raised = Bent(raised, 1);

            if (!Follows(line, out ReachAnswer why))
            {
                tally.Add(why == ReachAnswer.OutOfReach ? 1 : 2, why);
                return false;
            }

            if (!side.PastTheFixed || Touches(real[0], rest) || Touches(real[2], rest) || Touches(real[4], rest))
            {
                tally.Add(3, ReachAnswer.Neighbour);
                return false;
            }

            if (!FingersIn(real[2], thing.Pieces)) return false; // over the thing or past it
            foreach ((float height, bool level) in Travels)
            {
                if (Travel(thing, height, level ? 0f : pitch, line, above, withdrawn, raised, rest, ref tally)) return true;
            }

            return false;
        }

        /// <summary>What the joints for <paramref name="at"/> would run into, as the app's probe names it.</summary>
        private ReachAnswer Why(in Knot at, in ArmSolution solved)
        {
            Span<float> wrist = stackalloc float[1];
            Vector3 to = ArmKinematics.ProjectToWorkspace(_profile, at.Wrist, LowestWrist);
            ArmKinematics.TryInverse(_profile, to, at.Pitch, out float yaw, out float proximal, out float distal, wrist, out bool clamped);
            proximal = 2 * MathF.Atan2(to.Z - _profile.BaseHeight, MathF.Sqrt(to.X * to.X + to.Y * to.Y)) - proximal; // mirrored: the elbow up
            distal = -distal;
            CollisionHit hit = ArmCollision.Check(_profile, _model, new ArmPose(yaw, proximal, distal, at.Pitch - proximal - distal, solved.Pose.Roll));
            return clamped || hit.Kind == CollisionHitKind.JointLimit ? ReachAnswer.OutOfReach : hit.Kind == CollisionHitKind.Floor ? ReachAnswer.Floor : ReachAnswer.OwnChassis;
        }

        /// <summary>The app's solver, asked as its clutch asks it: never for a wrist below the lowest it lets the hand go.</summary>
        private ArmSolution Ask(ref ArmSolver solver, in Knot at) => solver.Solve(_profile, ArmKinematics.ProjectToWorkspace(_profile, at.Wrist, LowestWrist), at.Pitch, at.Roll);

        private static bool Exactly(in ArmSolution now) => now.Status == ArmSolveStatus.Exact && !now.ReachClamped;

        /// <summary>Whether the arm, standing at the line's start, comes along it exactly as the hand asks.</summary>
        private bool Follows(ReadOnlySpan<ArmPose> line, out ReachAnswer why)
        {
            var solver = new ArmSolver();
            solver.Reset(_profile, line[0]);
            Knot a = KnotAt(line[0]);
            for (int k = 1; k < line.Length; k++)
            {
                Knot b = KnotAt(line[k]);
                int steps = (int)Math.Ceiling(Vector3.Distance(PadsAt(line[k - 1]), PadsAt(line[k])) / PushSpeed / Tick);
                for (int n = k == 1 ? 0 : 1; n <= steps; n++)
                {
                    Knot at = Between(a, b, n / (float)steps);
                    ArmSolution now = Ask(ref solver, at);
                    if (Exactly(now)) continue;
                    why = Why(at, now);
                    return false;
                }

                a = b;
            }

            why = ReachAnswer.Reachable;
            return true;
        }

        // --- the way there, the push and the way back, as the app's own solver drives them ---

        private struct Knot
        {
            public double Seconds;
            public Vector3 Wrist;
            public float Pitch, Roll;
        }

        private static Knot Between(in Knot a, in Knot b, float part) => new Knot
        {
            Wrist = Vector3.Lerp(a.Wrist, b.Wrist, part), Pitch = a.Pitch + (b.Pitch - a.Pitch) * part, Roll = a.Roll + (b.Roll - a.Roll) * part,
        };

        private Knot KnotAt(in ArmPose q) => new Knot
        {
            Wrist = ArmKinematics.Forward(_profile, q.BaseYaw, q.Proximal, q.Distal), Pitch = q.Proximal + q.Distal + q.Wrist, Roll = q.Roll,
        };

        /// <summary>Puts a knot at the end; its time is what an operator's hand takes from the one before, or <paramref name="takes"/>.</summary>
        private static void Go(List<Knot> path, Knot to, double takes = -1)
        {
            if (path.Count > 0)
            {
                Knot a = path[path.Count - 1];
                double turn = Math.Abs(Math.IEEERemainder(Math.Atan2(to.Wrist.Y, to.Wrist.X) - Math.Atan2(a.Wrist.Y, a.Wrist.X), 2 * Math.PI));
                double t = Math.Max(Math.Max(Vector3.Distance(a.Wrist, to.Wrist) / WaySpeed, turn / YawSpeed),
                    Math.Max(Math.Abs(to.Pitch - a.Pitch), Math.Abs(to.Roll - a.Roll)) / WristSpeed);
                to.Seconds = a.Seconds + (takes >= 0 ? takes : t);
            }

            path.Add(to);
        }

        private bool Travel(Thing thing, float height, float pitch, ReadOnlySpan<ArmPose> line, in ArmPose above, in ArmPose withdrawn, in ArmPose raised,
            List<ConvexPiece> rest, ref Tally tally)
        {
            Knot a = KnotAt(_start), b = KnotAt(above);
            float both = _profile.ProximalLinkLength + _profile.DistalLinkLength - 0.004f, over = height - _profile.BaseHeight;
            float widest = MathF.Sqrt(both * both - over * over);
            float ra = Math.Min(new Vector2(a.Wrist.X, a.Wrist.Y).Length(), widest), rb = Math.Min(new Vector2(b.Wrist.X, b.Wrist.Y).Length(), widest);
            float ya = MathF.Atan2(a.Wrist.Y, a.Wrist.X), yb = MathF.Atan2(b.Wrist.Y, b.Wrist.X);
            var there = new List<Knot> { a };
            const int steps = 12;
            for (int k = 0; k <= steps; k++)
            {
                float part = k / (float)steps, r = ra + (rb - ra) * part, y = ya + (yb - ya) * part;
                there.Add(new Knot { Wrist = new Vector3(r * MathF.Cos(y), r * MathF.Sin(y), height), Pitch = a.Pitch + (pitch - a.Pitch) * part, Roll = a.Roll + (b.Roll - a.Roll) * part });
            }

            there.Add(b);
            var path = new List<Knot>();
            foreach (Knot k in there) Go(path, k);
            Go(path, KnotAt(line[0]));
            double began = path[path.Count - 1].Seconds;
            for (int k = 1; k < line.Length; k++) Go(path, KnotAt(line[k]), Vector3.Distance(PadsAt(line[k - 1]), PadsAt(line[k])) / PushSpeed);
            double ended = path[path.Count - 1].Seconds;
            Go(path, KnotAt(withdrawn));
            Go(path, KnotAt(raised));
            for (int k = there.Count - 1; k >= 0; k--) Go(path, there[k]);

            var solver = new ArmSolver();
            solver.Reset(_profile, _start);
            int at = 1;
            ArmPose behind = _start, middle = _start, last = _start;
            for (double s = 0; s <= path[path.Count - 1].Seconds + Tick; s += Tick)
            {
                while (at < path.Count - 1 && path[at].Seconds < s) at++;
                Knot p = path[at - 1], q = path[at];
                float part = q.Seconds > p.Seconds ? (float)Math.Min(1, (s - p.Seconds) / (q.Seconds - p.Seconds)) : 1f;
                Knot asked = Between(p, q, part);
                ArmSolution now = Ask(ref solver, asked);
                if (!Exactly(now) && s > began - 0.1 && s < ended + 0.1)
                {
                    ReachAnswer why = Why(asked, now);
                    tally.Add(why == ReachAnswer.OutOfReach ? 4 : 5, why);
                    return false;
                }

                // The robot's own check judges a command from where the arm is, up to a quarter of a second behind.
                CollisionHit hit = s >= Tick * 3 ? ArmCollision.CheckMove(_profile, _model, behind, now.Pose) : default;
                (behind, middle, last) = s == 0 ? (now.Pose, now.Pose, now.Pose) : (middle, last, now.Pose);
                if (hit.IsHit)
                {
                    tally.Add(5, hit.Kind == CollisionHitKind.Floor ? ReachAnswer.Floor : ReachAnswer.OwnChassis);
                    return false;
                }

                ArmPose stands = Bent(now.Pose, -1);
                if (!Touches(stands, rest) && !(s < began && Touches(stands, thing.Pieces))) continue;
                tally.Add(6, ReachAnswer.Neighbour);
                return false;
            }

            return true;
        }

        // --- the arm ---

        /// <summary>The joints with the pads' middle at <paramref name="p"/>, the elbow up; false out of reach.</summary>
        private bool Joints(Vector3 p, float pitch, float roll, out ArmPose q)
        {
            q = default;
            float upper = _profile.ProximalLinkLength, lower = _profile.DistalLinkLength;
            float s = MathF.Cos(roll) * Pads.Y - MathF.Sin(roll) * Pads.Z, u = MathF.Sin(roll) * Pads.Y + MathF.Cos(roll) * Pads.Z;
            float r = MathF.Sqrt(p.X * p.X + p.Y * p.Y);
            if (r < ShortestRadius) return false;
            float yaw = MathF.Atan2(p.Y, p.X) - MathF.Asin(Math.Clamp(s / r, -1f, 1f));
            float x = MathF.Sqrt(Math.Max(r * r - s * s, 0)) - Pads.X * MathF.Cos(pitch) + u * MathF.Sin(pitch);
            float z = p.Z - Pads.X * MathF.Sin(pitch) - u * MathF.Cos(pitch) - _profile.BaseHeight;
            float c = (x * x + z * z - upper * upper - lower * lower) / (2 * upper * lower);
            if (!(MathF.Abs(c) <= StraightestElbow)) return false;
            float distal = -MathF.Acos(c);
            float proximal = MathF.Atan2(z, x) - MathF.Atan2(lower * MathF.Sin(distal), upper + lower * MathF.Cos(distal));
            q = new ArmPose(yaw, proximal, distal, pitch - proximal - distal, roll);
            return Inside(_model.BaseYaw, yaw) && Inside(_model.Proximal, proximal) && Inside(_model.Distal, distal) && Inside(_model.Wrist, q.Wrist) && Inside(_model.Roll, roll);
        }

        private static bool Inside(in AngleRange range, float angle) => angle > range.Min + RangeSpare && angle < range.Max - RangeSpare;

        /// <summary>The pose with what the arm's own weight turns each joint by added (<paramref name="sign"/> 1) or taken off (-1).</summary>
        private ArmPose Bent(in ArmPose q, int sign)
        {
            Span<LinkFrame> frames = stackalloc LinkFrame[5];
            ArmCollision.ComputeFrames(_profile, q, frames);
            Span<float> by = stackalloc float[5];
            for (int joint = 0; joint < by.Length; joint++)
            {
                LinkFrame frame = frames[joint];
                Vector3 own = joint == 0 ? Vector3.UnitZ : joint == 4 ? Vector3.UnitX : -Vector3.UnitY;
                Vector3 axis = Vector3.Transform(own, frame.Rotation), at = frame.ToBase(Vector3.Zero);
                float torque = 0;
                foreach ((ArmLink link, float mass, Vector3 where) in Weights)
                {
                    if ((int)link >= joint) torque += mass * Gravity * Vector3.Dot(_up, Vector3.Cross(axis, frames[(int)link].ToBase(where) - at));
                }

                by[joint] = sign * torque / Stiffness;
            }

            return new ArmPose(q.BaseYaw + by[0], q.Proximal + by[1], q.Distal + by[2], q.Wrist + by[3], q.Roll + by[4]);
        }

        private Vector3 PadsAt(in ArmPose q)
        {
            Span<LinkFrame> frames = stackalloc LinkFrame[5];
            ArmCollision.ComputeFrames(_profile, q, frames);
            return frames[(int)ArmLink.Gripper].ToBase(Pads);
        }

        private static ConvexPiece Placed(in LinkFrame frame, Vector3 center, Quaternion turn, Vector3 half)
        {
            Quaternion r = frame.Rotation * turn;
            return ConvexPiece.Box(frame.ToBase(center), Vector3.Transform(Vector3.UnitX, r), Vector3.Transform(Vector3.UnitY, r), Vector3.Transform(Vector3.UnitZ, r), half);
        }

        private bool Touches(in ArmPose q, List<ConvexPiece> obstacles)
        {
            Span<LinkFrame> frames = stackalloc LinkFrame[5];
            ArmCollision.ComputeFrames(_profile, q, frames);
            var arm = new List<ConvexPiece>();
            foreach (CollisionBody body in _model.Bodies)
            {
                if (body.Name != FingerA && body.Name != FingerB) arm.Add(Placed(frames[(int)body.Link], body.Center, body.Rotation, body.HalfExtents));
            }

            foreach ((Vector3 center, Vector3 half) in ClosedFingers) arm.Add(Placed(frames[(int)ArmLink.Gripper], center, Quaternion.Identity, half));
            return ConvexPiece.AnyNearer(arm, obstacles, Clear);
        }

        private bool FingersIn(in ArmPose q, List<ConvexPiece> thing)
        {
            Span<LinkFrame> frames = stackalloc LinkFrame[5];
            ArmCollision.ComputeFrames(_profile, q, frames);
            var fingers = new List<ConvexPiece>();
            foreach ((Vector3 center, Vector3 half) in ClosedFingers) fingers.Add(Placed(frames[(int)ArmLink.Gripper], center, Quaternion.Identity, half));
            return ConvexPiece.AnyNearer(fingers, thing, 0f);
        }
    }
}
