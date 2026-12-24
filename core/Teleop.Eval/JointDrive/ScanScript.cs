using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text;
using Teleop.RobotArm.Collision;
using Teleop.RobotArm.Types;

namespace Teleop.Eval.JointDrive
{
    /// <summary>Where the wrist camera sits and what the scan keeps clear of (docs/adr/0040 amendment 1).</summary>
    public sealed class ScanOptions
    {
        /// <summary>The twin's wrist camera (core/Scenes/jetrover-bench.json <c>wrist</c>): in the wrist link's frame, 10 cm forward and 5 cm up.</summary>
        public static readonly Vector3 TwinMountPosition = new Vector3(0.10f, 0f, 0.05f);

        /// <summary>The twin's wrist camera looks at (0.26, 0, -0.01) from there: 20.6 degrees below the wrist link's +x.</summary>
        public static readonly float TwinMountPitchDown = MathF.Atan2(0.06f, 0.16f);

        /// <summary>The camera's optical centre in the wrist link's frame (x along the link, z up at rest), metres.</summary>
        public Vector3 MountPosition = TwinMountPosition;

        /// <summary>Its optical axis below the wrist link's +x, radians.</summary>
        public float MountPitchDown = TwinMountPitchDown;

        /// <summary>The pause at each viewpoint, seconds: the arm settles, then the cameras take still frames.</summary>
        public double HoldSeconds = 1.5;

        /// <summary>The tallest object on the table under the scan, metres: no part of the arm or the camera comes lower than its top (plus allowances).</summary>
        public float ObjectHeightMeters = 0.15f;

        /// <summary>The hand-eye sweep's board: the centre of the ChArUco board lying on the table, base frame x, y, metres.</summary>
        public Vector2 Board = new Vector2(0.38f, 0f);

        /// <summary>The board's long side (9 squares) across the robot's front, along the base frame's y: so it fits the camera's wider axis.</summary>
        public bool BoardLongSideAcross = true;

        /// <summary>No viewpoint turns the base further right (negative yaw) than this, degrees; never wider than -60. The building
        /// column at the robot's right is in no collision model (its face 0.34 m from the turntable axis, front corner 0.05 m
        /// ahead, as fitted on 2026-12-02): at -60 the arm's plane passes 12.7 cm from that corner. -40 keeps about 10 cm even
        /// with the robot 5 cm nearer to it, for a session that cannot measure where the robot now stands (--scan-yaw-min).</summary>
        public float MinYawDeg = -60f;

        public void Validate()
        {
            if (!(HoldSeconds >= 1.0 && HoldSeconds <= 5.0)) throw new ArgumentException("--scan-hold must be in [1, 5] s");
            if (!(ObjectHeightMeters >= 0f && ObjectHeightMeters <= 0.25f)) throw new ArgumentException("--object-height-cm must be in [0, 25]");
            if (!(MountPitchDown >= -0.2f && MountPitchDown <= 1.2f)) throw new ArgumentException("--camera-mount's pitch must be in [-11, 69] degrees below the wrist");
            if (!(MathF.Abs(MountPosition.X) <= 0.2f && MathF.Abs(MountPosition.Y) <= 0.1f && MathF.Abs(MountPosition.Z) <= 0.15f))
                throw new ArgumentException("--camera-mount's position must be within 20 cm of the wrist joint");
            if (!(MinYawDeg >= -60f && MinYawDeg <= 60f)) throw new ArgumentException("--scan-yaw-min must be in [-60, 60] degrees (never further right than -60: the column)");
            float rb = Board.Length();
            if (!(rb >= 0.25f && rb <= 0.50f && MathF.Abs(MathF.Atan2(Board.Y, Board.X)) <= 0.8f))
                throw new ArgumentException("--board must be 25-50 cm from the arm's base, within 45 degrees of straight ahead");
        }
    }

    /// <summary>One place the scan stops and holds, with where the camera is and what it looks at.</summary>
    public readonly struct ScanViewpoint
    {
        public readonly int Index;
        public readonly string Ring;
        public readonly float YawDeg;
        public readonly float CameraPitchDeg;
        public readonly ArmPose Pose;
        public readonly Vector3 Wrist, Camera, Hit;

        /// <summary>The distance along the camera's axis to the table, metres.</summary>
        public readonly float Range;

        /// <summary>When the arm arrives (plan seconds) and starts its hold.</summary>
        public readonly double Arrive;

        public ScanViewpoint(int index, string ring, float yawDeg, float cameraPitchDeg, ArmPose pose, Vector3 wrist, Vector3 camera, Vector3 hit, float range, double arrive)
        {
            Index = index;
            Ring = ring;
            YawDeg = yawDeg;
            CameraPitchDeg = cameraPitchDeg;
            Pose = pose;
            Wrist = wrist;
            Camera = camera;
            Hit = hit;
            Range = range;
            Arrive = arrive;
        }
    }

    /// <summary>
    /// joint-drive's <c>scan</c> and <c>handeye</c> scripts (docs/adr/0040 amendment 1): the DaBai on the wrist swept slowly over the
    /// table workspace, stopping at each viewpoint so every camera takes still frames, for scene reconstruction (<c>scan</c>) and for the
    /// wrist camera's hand-eye calibration against a ChArUco board lying on the table (<c>handeye</c>).
    ///
    /// <para><b>The viewpoints.</b> Rings at one camera pitch each, whose optical axis meets the table at one distance from the base, at a
    /// fan of base yaws: <c>scan</c> three rings (oblique and far, middle, steep and near: camera pitch -50, -60, -75 degrees, the axis
    /// meeting the table 0.55, 0.45, 0.35 m out) at yaws -60..60 degrees every 20, so the table in front is seen from many directions; <c>handeye</c> three rings all aimed at the board, at yaws -15..15 every 7.5 about it, and each
    /// ring's straight-ahead view held again with the wrist pitched 5 degrees up and down (the rotations a hand-eye solve needs). In each ring the wrist is put 2 cm above the lowest height
    /// the checks below allow (or midway up the heights that pass, when they span less than 4 cm). The roll stays at 0 and the gripper as it is.</para>
    ///
    /// <para><b>Every pose and every path is checked</b> before anything moves, against a model stricter than RobotHost's (RobotHost
    /// still checks every command against the robot's own): the JetRover's collision model (docs/adr/0020) with the camera added to the
    /// wrist (the DaBai DCW's 90 x 25 x 25 mm grown 1 cm all round, also kept off the distal link, which the model does not test against
    /// the wrist), and the floor raised to the tallest object on the table plus 2 cm (the real table top measured 1.7 cm above the model's
    /// floor, docs/adr/0040 "P0 as built"). Script legs stay inside the envelope (the IK's ranges less the margin). The approach from where
    /// the arm is and the return home are held to the model with the camera. A viewpoint that fails is left out, and the dry run says why.</para>
    ///
    /// <para><b>Slowly</b>: every leg is a minimum-jerk move whose peak joint speed is the session's --speed, at most
    /// <see cref="MaxSpeedRadPerSec"/>, and the commands carry that speed; the approach and return are DrivePlan's 0.5 rad/s.</para>
    /// </summary>
    public static class ScanScript
    {
        /// <summary>The fastest any scan leg may move a joint, rad/s.</summary>
        public const float MaxSpeedRadPerSec = 0.5f;

        /// <summary>The DaBai DCW's depth range is 0.2-2.5 m (its datasheet); the scan keeps the table 25 cm to 1 m along the axis.</summary>
        public const float MinRangeMeters = 0.25f, MaxRangeMeters = 1.0f;

        /// <summary>The DaBai DCW's depth field of view (79 x 62 degrees, its datasheet), for the footprints drawn.</summary>
        public const float DepthHfovDeg = 79f, DepthVfovDeg = 62f;

        /// <summary>Its colour field of view as calibrated (docs/adr/0014 amendment 4: 87 x 57 degrees), for the board's visibility.</summary>
        public const float ColorHfovDeg = 87f, ColorVfovDeg = 57f;

        /// <summary>Room kept above the model's table top. Fits of the arm with its joints as read put the table 0.179-0.195 m below the base origin,
        /// against 0.196 in the model and in the Femto Bolts' fit of the chassis (ADR 0040 amendment 4): while the shoulder reads about 7 degrees
        /// high, the real wrist sits up to 3 cm lower than the plan's FK at full reach.</summary>
        public const float TableAllowanceMeters = 0.02f;

        /// <summary>How much higher than the lowest valid wrist height each ring is put, metres.</summary>
        public const float CushionMeters = 0.02f;

        /// <summary>The DaBai DCW: 89.8 x 25.1 x 25.1 mm, the long side across the wrist.</summary>
        public static readonly Vector3 CameraHalfExtents = new Vector3(0.0126f, 0.0449f, 0.0126f);

        /// <summary>Added all round the camera's box: its bracket, its cable's exit and where the mount really is.</summary>
        public const float CameraAllowanceMeters = 0.01f;

        public static readonly float[] ScanYawsDeg = { -60f, -40f, -20f, 0f, 20f, 40f, 60f };

        /// <summary><c>scan</c>'s rings: camera pitch (degrees, below the horizon negative) and where its axis meets the table (metres from the base).</summary>
        public static readonly (string Name, float PitchDeg, float HitRadius)[] ScanRings = { ("far", -50f, 0.55f), ("mid", -60f, 0.45f), ("near", -75f, 0.35f) };

        public static readonly float[] HandEyeYawsDeg = { -15f, -7.5f, 0f, 7.5f, 15f };

        /// <summary>
        /// <c>handeye</c>'s rings: camera pitch, every axis meeting the table at the board's distance. The JetRover's 26 cm of reach allows
        /// little more than these over a board 38 cm out (and the board must stay wholly in view).
        /// </summary>
        public static readonly (string Name, float PitchDeg)[] HandEyeRings = { ("oblique", -65f), ("middle", -70f), ("steep", -75f) };

        /// <summary>Each hand-eye ring's straight-ahead view is held again with the wrist pitched this much up and down, the wrist where it was.</summary>
        public const float HandEyeTiltDeg = 5f;

        public static bool IsScan(DriveScript script) => script == DriveScript.Scan || script == DriveScript.HandEye;

        public static float TableTopZ(ArmCollisionModel model) => model.FloorZ;

        /// <summary>The camera's box on the wrist link, behind its optical centre, turned down with its axis.</summary>
        public static CollisionBody CameraBody(ScanOptions o)
        {
            Quaternion down = Quaternion.CreateFromAxisAngle(Vector3.UnitY, o.MountPitchDown); // +x tilted toward -z
            Vector3 back = Vector3.Transform(new Vector3(-CameraHalfExtents.X, 0f, 0f), down);
            return new CollisionBody("camera", ArmLink.Wrist, o.MountPosition + back, down, CameraHalfExtents + new Vector3(CameraAllowanceMeters));
        }

        /// <summary>
        /// The model a scan is checked against: the robot's own with the camera on the wrist, and with <paramref name="raisedFloor"/> the
        /// floor at the tallest object's top plus <see cref="TableAllowanceMeters"/>.
        /// </summary>
        public static ArmCollisionModel ModelFor(ArmCollisionModel model, ScanOptions o, bool raisedFloor)
        {
            int n = model.Bodies.Length, m = model.Boxes.Length;
            var bodies = new CollisionBody[n + 1];
            Array.Copy(model.Bodies, bodies, n);
            bodies[n] = CameraBody(o);
            var pairs = new List<(int, int)>();
            var bodyBoxes = new List<(int, int)>();
            for (int i = 0; i < n; i++)
            {
                for (int j = i + 1; j < n; j++) if (model.IgnoresBodyPair(i, j)) pairs.Add((i, j));
                for (int k = 0; k < m; k++) if (model.IgnoresBodyBox(i, k)) bodyBoxes.Add((i, k));
            }

            float floor = raisedFloor ? TableTopZ(model) + o.ObjectHeightMeters + TableAllowanceMeters : model.FloorZ;
            return new ArmCollisionModel(model.Name + "+camera" + (raisedFloor ? "+objects" : ""), bodies, model.Boxes, floor, model.Margin, model.BaseYaw,
                model.Proximal, model.Distal, model.Wrist, model.Roll, model.Home, pairs.ToArray(), bodyBoxes.ToArray(), model.Source);
        }

        /// <summary>
        /// A pose the scan may take: valid by <paramref name="scanModel"/> (<see cref="ModelFor"/>), and the camera (its last body) clear of
        /// the distal link by the model's margin, which the model itself never tests against a wrist body.
        /// </summary>
        public static bool PoseValid(in RobotArmProfile profile, ArmCollisionModel scanModel, in ArmPose pose, out string why)
        {
            CollisionHit hit = ArmCollision.Check(profile, scanModel, pose);
            if (hit.IsHit)
            {
                why = hit.Describe(scanModel);
                return false;
            }

            Span<LinkFrame> frames = stackalloc LinkFrame[5];
            ArmCollision.ComputeFrames(profile, pose, frames);
            int cam = scanModel.Bodies.Length - 1;
            CollisionBody c = scanModel.Bodies[cam];
            Quaternion cr = frames[(int)ArmLink.Wrist].Rotation * c.Rotation;
            Vector3 cc = frames[(int)ArmLink.Wrist].ToBase(c.Center);
            var pad = new Vector3(scanModel.Margin);
            for (int i = 0; i < cam; i++)
            {
                CollisionBody b = scanModel.Bodies[i];
                if (b.Link != ArmLink.Distal) continue;
                Quaternion br = frames[(int)b.Link].Rotation * b.Rotation;
                if (ArmCollision.BoxesOverlap(cc, Vector3.Transform(Vector3.UnitX, cr), Vector3.Transform(Vector3.UnitY, cr), Vector3.Transform(Vector3.UnitZ, cr),
                        c.HalfExtents + pad, frames[(int)b.Link].ToBase(b.Center), Vector3.Transform(Vector3.UnitX, br), Vector3.Transform(Vector3.UnitY, br),
                        Vector3.Transform(Vector3.UnitZ, br), b.HalfExtents))
                {
                    why = $"camera against {b.Name}";
                    return false;
                }
            }

            why = "";
            return true;
        }

        /// <summary>Every pose on the straight joint-space path, at most <see cref="DrivePlan.PathStepRadians"/> apart, valid (and inside the envelope when given).</summary>
        public static bool PathValid(in RobotArmProfile profile, ArmCollisionModel scanModel, DriveEnvelope? envelope, in ArmPose from, in ArmPose to, out string why)
        {
            int steps = Math.Max(1, (int)MathF.Ceiling(from.MaxJointDelta(to) / DrivePlan.PathStepRadians));
            for (int s = 0; s <= steps; s++)
            {
                ArmPose p = ArmPose.Lerp(from, to, s / (float)steps);
                if (envelope.HasValue && !envelope.Value.Contains(p))
                {
                    why = $"leaves the envelope at {DrivePlan.Describe(p)}";
                    return false;
                }

                if (!PoseValid(profile, scanModel, p, out why))
                {
                    why += $" at {DrivePlan.Describe(p)}";
                    return false;
                }
            }

            why = "";
            return true;
        }

        /// <summary>The camera's optical centre, axis and image up in the base frame at <paramref name="pose"/>.</summary>
        public static void CameraPose(in RobotArmProfile profile, in ArmPose pose, ScanOptions o, out Vector3 position, out Vector3 forward, out Vector3 up, out Vector3 right)
        {
            Span<LinkFrame> frames = stackalloc LinkFrame[5];
            ArmCollision.ComputeFrames(profile, pose, frames);
            LinkFrame w = frames[(int)ArmLink.Wrist];
            float p = o.MountPitchDown;
            position = w.ToBase(o.MountPosition);
            forward = Vector3.Normalize(Vector3.Transform(new Vector3(MathF.Cos(p), 0f, -MathF.Sin(p)), w.Rotation));
            up = Vector3.Normalize(Vector3.Transform(new Vector3(MathF.Sin(p), 0f, MathF.Cos(p)), w.Rotation));
            right = Vector3.Cross(forward, up); // the image's +x: the wrist's -y
        }

        /// <summary>Where a ray from <paramref name="origin"/> along <paramref name="direction"/> meets the plane z = <paramref name="planeZ"/>, if it does ahead.</summary>
        public static bool RayHitsPlane(Vector3 origin, Vector3 direction, float planeZ, out Vector3 hit, out float distance)
        {
            hit = default;
            distance = float.NaN;
            if (direction.Z > -1e-4f) return false;
            distance = (planeZ - origin.Z) / direction.Z;
            if (!(distance > 0f)) return false;
            hit = origin + distance * direction;
            return true;
        }

        /// <summary>
        /// The elbow-up joints that put the wrist link at <paramref name="radius"/>, <paramref name="height"/> in the plane of
        /// <paramref name="yaw"/>, its +x at <paramref name="wristPitch"/> above the horizon (proximal + distal + wrist), roll 0. False out of reach.
        /// </summary>
        public static bool TrySolveElbowUp(in RobotArmProfile profile, float yaw, float radius, float height, float wristPitch, out ArmPose pose)
        {
            pose = default;
            float l1 = profile.ProximalLinkLength, l2 = profile.DistalLinkLength;
            float dz = height - profile.BaseHeight;
            float reach = MathF.Sqrt(radius * radius + dz * dz);
            if (!(radius > 0.01f) || reach >= l1 + l2 - 1e-3f || reach <= MathF.Abs(l1 - l2) + 0.02f) return false;
            float gamma = MathF.Acos(Math.Clamp((l1 * l1 + l2 * l2 - reach * reach) / (2f * l1 * l2), -1f, 1f));
            float alpha = MathF.Acos(Math.Clamp((l1 * l1 + reach * reach - l2 * l2) / (2f * l1 * reach), -1f, 1f));
            float proximal = MathF.Atan2(dz, radius) + alpha;
            float distal = -(MathF.PI - gamma);
            pose = new ArmPose(yaw, proximal, distal, wristPitch - proximal - distal, 0f);
            return true;
        }

        /// <summary>
        /// The pose of one viewpoint: the camera at <paramref name="pitchDeg"/>, its axis meeting the table <paramref name="hitRadius"/> from the
        /// base at <paramref name="yawDeg"/>, the wrist as low as <paramref name="check"/> allows from <paramref name="lowest"/> up, then
        /// <see cref="CushionMeters"/> higher. False, with the last reason, when no height works.
        /// </summary>
        internal static bool TryViewpoint(in RobotArmProfile profile, ArmCollisionModel model, ScanOptions o, float yawDeg, float pitchDeg, float hitRadius,
            Func<ArmPose, string?> check, out ArmPose pose, out string why)
        {
            const float deg = MathF.PI / 180f;
            float pitch = pitchDeg * deg, wristPitch = pitch + o.MountPitchDown, yaw = yawDeg * deg;
            float table = TableTopZ(model);
            // The camera's offset from the wrist in the arm's plane (x radial, z up) at this wrist pitch.
            float c = MathF.Cos(wristPitch), s = MathF.Sin(wristPitch);
            float offR = o.MountPosition.X * c - o.MountPosition.Z * s, offZ = o.MountPosition.X * s + o.MountPosition.Z * c;
            pose = default;
            why = "no wrist height between -0.05 and 0.30 m";
            // Every wrist height on a 5 mm grid; the lowest that passes starts a run of heights that pass, and the pose is the one
            // CushionMeters up that run, or its middle when the run is shorter than twice that.
            var run = new List<ArmPose>();
            for (int i = 0; i <= 70; i++)
            {
                float z = -0.05f + 0.005f * i;
                float radius = hitRadius - offR - (z + offZ - table) / MathF.Tan(-pitch);
                string? bad = TrySolveElbowUp(profile, yaw, radius, z, wristPitch, out ArmPose p) ? check(p) : $"out of reach at wrist height {z:0.000} m";
                if (bad == null)
                {
                    run.Add(p);
                    continue;
                }

                if (run.Count > 0) break;
                why = bad;
            }

            if (run.Count == 0) return false;
            int steps = (int)MathF.Round(CushionMeters / 0.005f);
            pose = run[Math.Min(steps, (run.Count - 1) / 2)];
            why = "";
            return true;
        }

        /// <summary>The camera's pitch at <paramref name="pose"/>, degrees, below the horizon negative.</summary>
        public static float CameraPitchDeg(in RobotArmProfile profile, in ArmPose pose, ScanOptions o)
        {
            CameraPose(profile, pose, o, out _, out Vector3 forward, out _, out _);
            return MathF.Asin(Math.Clamp(forward.Z, -1f, 1f)) * 180f / MathF.PI;
        }

        /// <summary>The board's corners on the table, for the visibility check: 7 x 9 squares of 28 mm (docs/adr/0014 amendment 4).</summary>
        public static Vector3[] BoardCorners(ScanOptions o, float tableZ)
        {
            float hx = 0.5f * (o.BoardLongSideAcross ? 7 : 9) * 0.028f, hy = 0.5f * (o.BoardLongSideAcross ? 9 : 7) * 0.028f;
            var b = new Vector3(o.Board.X, o.Board.Y, tableZ);
            return new[] { b + new Vector3(-hx, -hy, 0f), b + new Vector3(hx, -hy, 0f), b + new Vector3(hx, hy, 0f), b + new Vector3(-hx, hy, 0f), b };
        }

        /// <summary>Whether every point projects inside the colour image with <paramref name="marginDeg"/> to spare at each edge.</summary>
        public static bool InView(Vector3 camera, Vector3 forward, Vector3 up, Vector3 right, IEnumerable<Vector3> points, float marginDeg)
        {
            float th = MathF.Tan((ColorHfovDeg / 2f - marginDeg) * MathF.PI / 180f), tv = MathF.Tan((ColorVfovDeg / 2f - marginDeg) * MathF.PI / 180f);
            foreach (Vector3 p in points)
            {
                Vector3 d = p - camera;
                float z = Vector3.Dot(d, forward);
                if (!(z > 0.05f)) return false;
                if (MathF.Abs(Vector3.Dot(d, right) / z) > th || MathF.Abs(Vector3.Dot(d, up) / z) > tv) return false;
            }

            return true;
        }

        /// <summary>
        /// Appends the scan from <paramref name="t"/> (the arm at <paramref name="current"/>, home after the approach): each viewpoint
        /// reached by a checked minimum-jerk leg at <paramref name="speed"/> and held. False, with the reason, when fewer than
        /// half the viewpoints can be taken, or the scan does not fit before <paramref name="end"/>.
        /// </summary>
        public static bool Append(DriveScript script, in RobotArmProfile profile, ArmCollisionModel model, in DriveEnvelope envelope, float speed,
            ref ArmPose current, ref double t, double end, List<DriveLeg> legs, ScanOptions o, out List<ScanViewpoint> viewpoints, out List<string> skipped,
            out string? error)
        {
            viewpoints = new List<ScanViewpoint>();
            skipped = new List<string>();
            error = null;
            if (!(speed > 0f && speed <= MaxSpeedRadPerSec))
            {
                error = FormattableString.Invariant($"a scan moves at most {MaxSpeedRadPerSec} rad/s; --speed {speed} is too fast");
                return false;
            }

            ArmCollisionModel scanModel = ModelFor(model, o, raisedFloor: true);
            float table = TableTopZ(model);
            bool handEye = script == DriveScript.HandEye;
            var plan = new List<(string Ring, float Yaw, float Pitch, float Hit)>();
            if (handEye)
            {
                float centre = MathF.Atan2(o.Board.Y, o.Board.X) * 180f / MathF.PI, hitR = o.Board.Length();
                for (int r = 0; r < HandEyeRings.Length; r++)
                {
                    // A serpentine: one ring left to right, the next back, so each ring starts where the last ended.
                    IEnumerable<float> yaws = r % 2 == 0 ? HandEyeYawsDeg : HandEyeYawsDeg.Reverse();
                    foreach (float y in yaws)
                    {
                        if (centre + y < o.MinYawDeg) continue;
                        plan.Add((HandEyeRings[r].Name, centre + y, HandEyeRings[r].PitchDeg, hitR));
                        if (y == 0f)
                        {
                            // The same wrist, pitched up and down: a hit radius of NaN marks a tilt of the viewpoint before it.
                            plan.Add((HandEyeRings[r].Name + "+tilt", centre, HandEyeRings[r].PitchDeg + HandEyeTiltDeg, float.NaN));
                            plan.Add((HandEyeRings[r].Name + "-tilt", centre, HandEyeRings[r].PitchDeg - HandEyeTiltDeg, float.NaN));
                        }
                    }
                }
            }
            else
            {
                for (int r = 0; r < ScanRings.Length; r++)
                {
                    IEnumerable<float> yaws = r % 2 == 0 ? ScanYawsDeg : ScanYawsDeg.Reverse();
                    foreach (float y in yaws)
                        if (y >= o.MinYawDeg) plan.Add((ScanRings[r].Name, y, ScanRings[r].PitchDeg, ScanRings[r].HitRadius));
                }
            }

            Vector3[] board = BoardCorners(o, table);
            DriveEnvelope env = envelope;
            RobotArmProfile prof = profile;
            double start = t;
            string? Check(ArmPose p)
            {
                if (!env.Contains(p)) return "outside the envelope";
                if (!PoseValid(prof, scanModel, p, out string why)) return why;
                CameraPose(prof, p, o, out Vector3 cam, out Vector3 fwd, out Vector3 up, out Vector3 right);
                if (!RayHitsPlane(cam, fwd, table, out _, out float range) || range < MinRangeMeters || range > MaxRangeMeters)
                    return FormattableString.Invariant($"the table is {range:0.00} m along the camera's axis, outside {MinRangeMeters}-{MaxRangeMeters} m");
                if (handEye && !InView(cam, fwd, up, right, board, 4f)) return "the board is not wholly in view";
                return null;
            }

            int index = 0;
            Span<LinkFrame> frames = stackalloc LinkFrame[5];
            ArmPose home = model.Home;
            ArmPose? centrePose = null;
            foreach ((string ring, float yaw, float pitch, float hit) in plan)
            {
                ArmPose pose;
                string why;
                if (float.IsNaN(hit))
                {
                    // A tilt: the last straight-ahead viewpoint's wrist, its pitch joint turned by the tilt.
                    ArmPose? c = centrePose;
                    float tilt = (pitch - (c.HasValue ? CameraPitchDeg(prof, c.Value, o) : pitch)) * MathF.PI / 180f;
                    pose = c.HasValue ? new ArmPose(c.Value.BaseYaw, c.Value.Proximal, c.Value.Distal, c.Value.Wrist + tilt, c.Value.Roll) : default;
                    why = c.HasValue ? Check(pose) ?? "" : "its straight-ahead viewpoint was left out";
                    if (why.Length > 0)
                    {
                        skipped.Add(FormattableString.Invariant($"{ring} at yaw {yaw:0}°: {why}"));
                        continue;
                    }
                }
                else if (!TryViewpoint(profile, model, o, yaw, pitch, hit, Check, out pose, out why))
                {
                    skipped.Add(FormattableString.Invariant($"{ring} at yaw {yaw:0}°: {why}"));
                    if (MathF.Abs(yaw - (handEye ? MathF.Atan2(o.Board.Y, o.Board.X) * 180f / MathF.PI : 0f)) < 1e-3f) centrePose = null;
                    continue;
                }
                else if (handEye && MathF.Abs(yaw - MathF.Atan2(o.Board.Y, o.Board.X) * 180f / MathF.PI) < 1e-3f)
                {
                    centrePose = pose;
                }

                // Straight there when that path passes; else by way of the arm tucked as home holds it, at this yaw and then at the next.
                var via = new List<ArmPose> { pose };
                if (!PathValid(profile, scanModel, envelope, current, pose, out string pathWhy))
                {
                    var a = new ArmPose(current.BaseYaw, home.Proximal, home.Distal, home.Wrist, 0f);
                    var b = new ArmPose(pose.BaseYaw, home.Proximal, home.Distal, home.Wrist, 0f);
                    via = new List<ArmPose> { a, b, pose };
                    ArmPose from = current;
                    bool ok = true;
                    foreach (ArmPose to in via)
                    {
                        if (!PathValid(profile, scanModel, envelope, from, to, out string viaWhy))
                        {
                            ok = false;
                            pathWhy += "; by way of home's arm: " + viaWhy;
                            break;
                        }

                        from = to;
                    }

                    if (!ok)
                    {
                        skipped.Add(FormattableString.Invariant($"{ring} at yaw {yaw:0}°: no checked path there from {DrivePlan.Describe(current)}: {pathWhy}"));
                        continue;
                    }
                }

                for (int k = 0; k < via.Count; k++)
                {
                    if (current.MaxJointDelta(via[k]) <= 1e-4f && k < via.Count - 1) continue;
                    double d = DrivePlan.SmoothDuration(current.MaxJointDelta(via[k]), speed);
                    bool last = k == via.Count - 1;
                    legs.Add(new DriveLeg(t, d, last ? o.HoldSeconds : 0.0, current, via[k], LegPhase.Script, speed));
                    t += d;
                    current = via[k];
                }

                CameraPose(profile, pose, o, out Vector3 cam, out Vector3 fwd, out _, out _);
                RayHitsPlane(cam, fwd, table, out Vector3 at, out float range);
                ArmCollision.ComputeFrames(profile, pose, frames);
                viewpoints.Add(new ScanViewpoint(++index, ring, yaw, pitch, pose, frames[(int)ArmLink.Wrist].Origin, cam, at, range, t));
                t += o.HoldSeconds;
            }

            if (viewpoints.Count * 2 < plan.Count)
            {
                error = $"only {viewpoints.Count} of {plan.Count} viewpoints can be taken ({string.Join("; ", skipped.Take(3))})";
                return false;
            }

            if (t > end)
            {
                error = FormattableString.Invariant($"the {(handEye ? "hand-eye sweep" : "scan")} takes {t - start:0.0} s; give --seconds {Math.Ceiling(t - start):0} or more");
                return false;
            }

            return true;
        }

        /// <summary>
        /// Every leg of a scan's plan against the camera's model: the approach (wherever the arm started) with the camera, the script's
        /// legs and the return with the camera and the raised floor, script legs inside the envelope too. Null when all pass.
        /// </summary>
        /// <remarks>
        /// An arm resting on its support (sagged onto it with its torque off, or parked) touches the model's fixed boxes where it starts.
        /// The approach's first move lifts it clear with only the contacts that pose already has allowed on the way, and must end clear
        /// (<see cref="DrivePlan.TryApproach"/>); it is checked here the same way. On 2026-12-20 this check alone refused that move, so a
        /// scan could not start from an arm ROBOT OFF had relaxed.
        /// </remarks>
        public static string? Verify(DrivePlan plan, in RobotArmProfile profile, ArmCollisionModel model, in DriveEnvelope envelope, ScanOptions o)
        {
            ArmCollisionModel withCamera = ModelFor(model, o, raisedFloor: false), raised = ModelFor(model, o, raisedFloor: true);
            foreach (DriveLeg leg in plan.Legs)
            {
                bool approach = leg.Phase == LegPhase.Approach;
                ArmCollisionModel against = approach ? withCamera : raised;
                string why;
                if (approach && !PoseValid(profile, withCamera, leg.From, out _))
                {
                    ArmCollisionModel? allowed = ArmContacts.AllowPoseContacts(profile, withCamera, leg.From, out string contacts);
                    if (allowed == null) return Fails(leg, $"it starts in a collision no support explains ({contacts})");
                    if (!PoseValid(profile, withCamera, leg.To, out why)) return Fails(leg, $"{why} where it lifts the arm to, {DrivePlan.Describe(leg.To)}");
                    against = allowed;
                }

                if (!PathValid(profile, against, leg.Phase == LegPhase.Script ? envelope : (DriveEnvelope?)null, leg.From, leg.To, out why)) return Fails(leg, why);
            }

            return null;
        }

        private static string Fails(in DriveLeg leg, string why) =>
            FormattableString.Invariant($"the {leg.Phase.ToString().ToLowerInvariant()} leg at {leg.Start:0.0} s fails with the camera on the wrist: {why}") +
            (leg.Phase == LegPhase.Approach ? ". Move the arm clear first (just move-arm 0.15 0 0.08), then run again" : "");

        /// <summary>The viewpoints as a table, and what was left out.</summary>
        public static void Print(TextWriter w, DrivePlan plan, in RobotArmProfile profile, ArmCollisionModel model, ScanOptions o)
        {
            float table = TableTopZ(model);
            w.WriteLine(FormattableString.Invariant(
                $"[joint-drive] {(plan.Script == DriveScript.HandEye ? "hand-eye sweep" : "scan")}: {plan.ScanViewpoints.Count} viewpoints, each held {o.HoldSeconds:0.0} s; the camera at ({o.MountPosition.X:0.000}, {o.MountPosition.Y:0.000}, {o.MountPosition.Z:0.000}) m on the wrist, ") +
                FormattableString.Invariant($"looking {o.MountPitchDown * 180 / MathF.PI:0.0}° below it; nothing lower than {table + o.ObjectHeightMeters + TableAllowanceMeters:0.000} m (objects up to {o.ObjectHeightMeters * 100:0} cm, the table at {table:0.000} m)"));
            if (plan.Script == DriveScript.HandEye)
                w.WriteLine(FormattableString.Invariant($"  the board's centre at ({o.Board.X:0.000}, {o.Board.Y:0.000}) m on the table, its long side {(o.BoardLongSideAcross ? "across the robot's front (along y)" : "pointing away from the robot (along x)")}"));
            w.WriteLine("   #  ring          yaw  pitch   arrive   wrist x,y,z (m)        camera x,y,z (m)       axis meets table x,y (m)  range   joints yaw/prox/dist/wrist (deg)");
            foreach (ScanViewpoint v in plan.ScanViewpoints)
            {
                w.WriteLine(FormattableString.Invariant(
                    $"  {v.Index,2}  {v.Ring,-12} {v.YawDeg,4:0}° {v.CameraPitchDeg,5:0}° {v.Arrive,7:0.0} s  {v.Wrist.X,6:0.000} {v.Wrist.Y,6:0.000} {v.Wrist.Z,6:0.000}   {v.Camera.X,6:0.000} {v.Camera.Y,6:0.000} {v.Camera.Z,6:0.000}   {v.Hit.X,6:0.000} {v.Hit.Y,6:0.000}            {v.Range,4:0.00} m  ") +
                    FormattableString.Invariant($"{Deg(v.Pose.BaseYaw),5:0} {Deg(v.Pose.Proximal),5:0} {Deg(v.Pose.Distal),5:0} {Deg(v.Pose.Wrist),5:0}"));
            }

            foreach (string s in plan.ScanSkipped) w.WriteLine("  left out: " + s);
            Clearances(plan, profile, model, o, out float lowest, out float lowestCamera, out double fastest);
            w.WriteLine(FormattableString.Invariant(
                $"  lowest point of the arm or camera on any path: {lowest - table:0.000} m above the table ({lowest:0.000} m); the camera's lowest {lowestCamera - table:0.000} m; fastest commanded joint {fastest:0.00} rad/s"));
        }

        /// <summary>Over every leg sampled at 48 Hz: the lowest body corner, the camera's lowest, and the fastest joint speed commanded.</summary>
        public static void Clearances(DrivePlan plan, in RobotArmProfile profile, ArmCollisionModel model, ScanOptions o, out float lowest, out float lowestCamera, out double fastest)
        {
            ArmCollisionModel m = ModelFor(model, o, raisedFloor: false);
            lowest = float.MaxValue;
            lowestCamera = float.MaxValue;
            fastest = 0;
            Span<LinkFrame> frames = stackalloc LinkFrame[5];
            const double dt = 1.0 / 48;
            ArmPose prev = plan.Sample(0);
            for (double t = 0; t <= plan.TotalSeconds; t += dt)
            {
                ArmPose p = plan.Sample(t);
                if (t > 0) fastest = Math.Max(fastest, prev.MaxJointDelta(p) / dt);
                prev = p;
                ArmCollision.ComputeFrames(profile, p, frames);
                for (int i = 0; i < m.Bodies.Length; i++)
                {
                    CollisionBody b = m.Bodies[i];
                    if (b.Link == ArmLink.Turntable) continue;
                    Quaternion r = frames[(int)b.Link].Rotation * b.Rotation;
                    Vector3 c = frames[(int)b.Link].ToBase(b.Center);
                    float low = c.Z - (MathF.Abs(Vector3.Transform(Vector3.UnitX, r).Z) * b.HalfExtents.X + MathF.Abs(Vector3.Transform(Vector3.UnitY, r).Z) * b.HalfExtents.Y +
                                       MathF.Abs(Vector3.Transform(Vector3.UnitZ, r).Z) * b.HalfExtents.Z);
                    lowest = Math.Min(lowest, low);
                    if (i == m.Bodies.Length - 1) lowestCamera = Math.Min(lowestCamera, low);
                }
            }
        }

        private static double Deg(float radians) => radians * 180.0 / Math.PI;

        /// <summary>
        /// A top view and a side view of the scan, as SVG, for the user to approve before the arm moves: the robot's body, the twin's table,
        /// the wrist's path, each viewpoint's camera, axis and depth footprint (clipped at 1 m), and in the side view the arm at each
        /// viewpoint over the objects' height.
        /// </summary>
        public static void WriteSvg(string path, DrivePlan plan, in RobotArmProfile profile, ArmCollisionModel model, ScanOptions o)
        {
            float table = TableTopZ(model), objects = table + o.ObjectHeightMeters + TableAllowanceMeters;
            var sb = new StringBuilder();
            string F(float v) => v.ToString("0.#", CultureInfo.InvariantCulture);
            // Top view: seen from above, the robot's front up the page, its left to the left; 400 px a metre, y 0.8..-0.8, x -0.25..0.95.
            const float ts = 400f, tLeft = 20f, tTop = 50f, tW = 640f, tH = 480f;
            (float, float) Top(Vector3 p) => (tLeft + (0.8f - p.Y) * ts, tTop + (0.95f - p.X) * ts);
            // Side view: each viewpoint in its own vertical plane, the distance from the base axis to the right; 900 px a metre.
            const float ss = 900f, sLeft = 700f, sTop = 50f, sW = 680f, sH = 480f;
            (float, float) Side(float r, float z) => (sLeft + 20f + (r + 0.02f) * ss, sTop + sH - 30f - (z - table) * ss);
            static string Hue(string ring) => ring.StartsWith("far") || ring.StartsWith("oblique") ? "#1e88e5" : ring.StartsWith("mid") ? "#43a047" : "#e53935";
            sb.AppendLine("<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"1400\" height=\"640\" font-family=\"sans-serif\" font-size=\"11\">");
            sb.AppendLine("<rect width=\"1400\" height=\"640\" fill=\"white\"/>");
            sb.AppendLine(FormattableString.Invariant($"<defs><clipPath id=\"top\"><rect x=\"{tLeft}\" y=\"{tTop}\" width=\"{tW}\" height=\"{tH}\"/></clipPath><clipPath id=\"side\"><rect x=\"{sLeft}\" y=\"{sTop}\" width=\"{sW}\" height=\"{sH}\"/></clipPath></defs>"));
            sb.AppendLine(FormattableString.Invariant($"<text x=\"20\" y=\"20\" font-size=\"14\">joint-drive {(plan.Script == DriveScript.HandEye ? "handeye" : "scan")}: {plan.ScanViewpoints.Count} viewpoints held {o.HoldSeconds:0.0} s, {plan.TotalSeconds:0} s in all, joints at most {Math.Max(plan.SpeedRadPerSec, DrivePlan.ApproachSpeedRadPerSec):0.##} rad/s (docs/adr/0040 amendment 1). Nothing moves until the user approves this.</text>"));
            sb.AppendLine(FormattableString.Invariant($"<text x=\"{tLeft}\" y=\"{tTop - 6}\" font-size=\"12\">From above (robot's front up): camera dots, axes to the table, depth footprints ({DepthHfovDeg:0}x{DepthVfovDeg:0} deg, clipped at 1 m)</text>"));
            sb.AppendLine(FormattableString.Invariant($"<text x=\"{sLeft}\" y=\"{sTop - 6}\" font-size=\"12\">From the side, each viewpoint in its own plane: shoulder-elbow-wrist-gripper tip, camera and axis</text>"));
            sb.AppendLine(FormattableString.Invariant($"<rect x=\"{tLeft}\" y=\"{tTop}\" width=\"{tW}\" height=\"{tH}\" fill=\"none\" stroke=\"#bbb\"/><rect x=\"{sLeft}\" y=\"{sTop}\" width=\"{sW}\" height=\"{sH}\" fill=\"none\" stroke=\"#bbb\"/>"));
            sb.AppendLine("<g clip-path=\"url(#top)\">");
            for (int g = -2; g <= 9; g++)
            {
                (float gx0, float gy) = Top(new Vector3(g * 0.1f, 0.8f, 0f));
                (float gx1, _) = Top(new Vector3(g * 0.1f, -0.8f, 0f));
                sb.AppendLine($"<line x1=\"{F(gx0)}\" y1=\"{F(gy)}\" x2=\"{F(gx1)}\" y2=\"{F(gy)}\" stroke=\"#eee\"/><text x=\"{F(gx0 + 2)}\" y=\"{F(gy - 2)}\" fill=\"#aaa\">x {g * 0.1f:0.0}</text>");
            }

            for (int g = -8; g <= 8; g += 2)
            {
                (float gx, float gy0) = Top(new Vector3(0.95f, g * 0.1f, 0f));
                (_, float gy1) = Top(new Vector3(-0.25f, g * 0.1f, 0f));
                sb.AppendLine($"<line x1=\"{F(gx)}\" y1=\"{F(gy0)}\" x2=\"{F(gx)}\" y2=\"{F(gy1)}\" stroke=\"#eee\"/><text x=\"{F(gx + 2)}\" y=\"{F(gy1 - 2)}\" fill=\"#aaa\">y {g * 0.1f:0.0}</text>");
            }

            void TopRect(float x0, float y0, float x1, float y1, string style)
            {
                (float ax, float ay) = Top(new Vector3(x1, y1, 0f));
                (float bx, float by) = Top(new Vector3(x0, y0, 0f));
                sb.AppendLine($"<rect x=\"{F(Math.Min(ax, bx))}\" y=\"{F(Math.Min(ay, by))}\" width=\"{F(Math.Abs(bx - ax))}\" height=\"{F(Math.Abs(by - ay))}\" {style}/>");
            }

            // The twin's table (core/Scenes/jetrover-bench.json): the real one is the user's, and the scan does not depend on it.
            TopRect(0.100f, -0.8f, 0.572f, 0.8f, "fill=\"#f3f3f3\" stroke=\"#999\"");
            foreach (CollisionBox b in model.Boxes) TopRect(b.Min.X, b.Min.Y, b.Max.X, b.Max.Y, "fill=\"#cfd8dc\" stroke=\"#78909c\" fill-opacity=\"0.5\"");
            Span<LinkFrame> frames = stackalloc LinkFrame[5];
            foreach (ScanViewpoint v in plan.ScanViewpoints)
            {
                CameraPose(profile, v.Pose, o, out Vector3 cam, out Vector3 fwd, out Vector3 up, out Vector3 right);
                float th = MathF.Tan(DepthHfovDeg / 2f * MathF.PI / 180f), tv = MathF.Tan(DepthVfovDeg / 2f * MathF.PI / 180f);
                var pts = new List<string>();
                foreach ((float a, float b) in new[] { (-1f, -1f), (1f, -1f), (1f, 1f), (-1f, 1f) })
                {
                    Vector3 ray = Vector3.Normalize(fwd + a * th * right + b * tv * up);
                    // A ray that meets the table beyond 1 m, or not at all, is drawn to 1 m.
                    Vector3 h = RayHitsPlane(cam, ray, table, out Vector3 hit, out float dist) && dist <= 1f ? hit : cam + ray;
                    (float x, float y) = Top(h);
                    pts.Add($"{F(x)},{F(y)}");
                }

                string hue = Hue(v.Ring);
                sb.AppendLine($"<polygon points=\"{string.Join(" ", pts)}\" fill=\"{hue}\" fill-opacity=\"0.04\" stroke=\"{hue}\" stroke-opacity=\"0.3\"/>");
                (float cx, float cy) = Top(cam);
                (float hx, float hy) = Top(v.Hit);
                sb.AppendLine($"<line x1=\"{F(cx)}\" y1=\"{F(cy)}\" x2=\"{F(hx)}\" y2=\"{F(hy)}\" stroke=\"{hue}\"/><circle cx=\"{F(cx)}\" cy=\"{F(cy)}\" r=\"3\" fill=\"{hue}\"/><circle cx=\"{F(hx)}\" cy=\"{F(hy)}\" r=\"2.5\" fill=\"none\" stroke=\"{hue}\"/>");
                sb.AppendLine($"<text x=\"{F(hx + 3)}\" y=\"{F(hy - 3)}\" fill=\"{hue}\">{v.Index}</text>");
            }

            if (plan.Script == DriveScript.HandEye)
            {
                Vector3[] c = BoardCorners(o, table);
                sb.AppendLine($"<polygon points=\"{string.Join(" ", c.Take(4).Select(p => { (float x, float y) = Top(p); return $"{F(x)},{F(y)}"; }))}\" fill=\"#000\" fill-opacity=\"0.2\" stroke=\"#000\"/>");
            }

            // The wrist's path, every 0.1 s.
            var wristPath = new List<string>();
            for (double t = 0; t <= plan.TotalSeconds; t += 0.1)
            {
                ArmCollision.ComputeFrames(profile, plan.Sample(t), frames);
                (float x, float y) = Top(frames[(int)ArmLink.Wrist].Origin);
                wristPath.Add($"{F(x)},{F(y)}");
            }

            sb.AppendLine($"<polyline points=\"{string.Join(" ", wristPath)}\" fill=\"none\" stroke=\"#333\" stroke-dasharray=\"3,2\"/>");
            (float ox, float oy) = Top(Vector3.Zero);
            sb.AppendLine($"<circle cx=\"{F(ox)}\" cy=\"{F(oy)}\" r=\"4\" fill=\"black\"/><text x=\"{F(ox + 6)}\" y=\"{F(oy + 4)}\">arm base</text>");
            sb.AppendLine("</g>");

            // Side view: the table, the objects' top (no part of the arm or camera below it), the arm at each viewpoint.
            sb.AppendLine("<g clip-path=\"url(#side)\">");
            for (int g = 0; g <= 7; g++)
            {
                (float gx, float gy0) = Side(g * 0.1f, table);
                (_, float gy1) = Side(g * 0.1f, table + 0.55f);
                sb.AppendLine($"<line x1=\"{F(gx)}\" y1=\"{F(gy0)}\" x2=\"{F(gx)}\" y2=\"{F(gy1)}\" stroke=\"#eee\"/><text x=\"{F(gx + 2)}\" y=\"{F(gy0 + 14)}\" fill=\"#999\">{g * 0.1f:0.0} m</text>");
            }

            for (int g = 1; g <= 5; g++)
            {
                (float gx0, float gy) = Side(-0.02f, table + g * 0.1f);
                (float gx1, _) = Side(0.72f, table + g * 0.1f);
                sb.AppendLine($"<line x1=\"{F(gx0)}\" y1=\"{F(gy)}\" x2=\"{F(gx1)}\" y2=\"{F(gy)}\" stroke=\"#eee\"/><text x=\"{F(gx0 + 2)}\" y=\"{F(gy - 2)}\" fill=\"#999\">{g * 10} cm above the table</text>");
            }

            (float t0x, float t0y) = Side(-0.02f, table);
            (float t1x, _) = Side(0.72f, table);
            sb.AppendLine($"<line x1=\"{F(t0x)}\" y1=\"{F(t0y)}\" x2=\"{F(t1x)}\" y2=\"{F(t0y)}\" stroke=\"#333\" stroke-width=\"2\"/>");
            (_, float oyS) = Side(0f, objects);
            sb.AppendLine($"<line x1=\"{F(t0x)}\" y1=\"{F(oyS)}\" x2=\"{F(t1x)}\" y2=\"{F(oyS)}\" stroke=\"#e53935\" stroke-dasharray=\"6,3\"/><text x=\"{F(t1x - 300)}\" y=\"{F(oyS + 14)}\" fill=\"#e53935\">no part of the arm below this: objects up to {o.ObjectHeightMeters * 100:0} cm (+2 cm)</text>");
            foreach (ScanViewpoint v in plan.ScanViewpoints)
            {
                ArmCollision.ComputeFrames(profile, v.Pose, frames);
                float yaw = v.Pose.BaseYaw;
                float R(Vector3 p) => p.X * MathF.Cos(yaw) + p.Y * MathF.Sin(yaw);
                Vector3 tip = frames[(int)ArmLink.Gripper].ToBase(new Vector3(0.15f, 0f, 0f));
                var pts = new[] { frames[(int)ArmLink.Proximal].Origin, frames[(int)ArmLink.Distal].Origin, frames[(int)ArmLink.Wrist].Origin, tip }
                    .Select(p => { (float x, float y) = Side(R(p), p.Z); return $"{F(x)},{F(y)}"; });
                string hue = Hue(v.Ring);
                sb.AppendLine($"<polyline points=\"{string.Join(" ", pts)}\" fill=\"none\" stroke=\"{hue}\" stroke-opacity=\"0.6\" stroke-width=\"2\"/>");
                (float cx, float cy) = Side(R(v.Camera), v.Camera.Z);
                (float hx, float hy) = Side(R(v.Hit), v.Hit.Z);
                sb.AppendLine($"<line x1=\"{F(cx)}\" y1=\"{F(cy)}\" x2=\"{F(hx)}\" y2=\"{F(hy)}\" stroke=\"{hue}\" stroke-opacity=\"0.5\"/><circle cx=\"{F(cx)}\" cy=\"{F(cy)}\" r=\"3\" fill=\"{hue}\"/>");
            }

            (float bx0, float by0) = Side(0f, 0f);
            sb.AppendLine($"<circle cx=\"{F(bx0)}\" cy=\"{F(by0)}\" r=\"4\" fill=\"black\"/><text x=\"{F(bx0 + 6)}\" y=\"{F(by0 - 6)}\">arm base origin</text>");
            sb.AppendLine("</g>");
            // Legend.
            float ly = 560f;
            string[] rings = plan.Script == DriveScript.HandEye ? new[] { "oblique", "middle", "steep" } : new[] { "far", "mid", "near" };
            for (int k = 0; k < rings.Length; k++)
            {
                string label = plan.Script == DriveScript.HandEye
                    ? FormattableString.Invariant($"{rings[k]} ring: camera {HandEyeRings[k].PitchDeg:0}° (and the tilts)")
                    : FormattableString.Invariant($"{rings[k]} ring: camera {ScanRings[k].PitchDeg:0}°, axis {ScanRings[k].HitRadius:0.00} m out");
                sb.AppendLine($"<rect x=\"{F(20 + k * 300)}\" y=\"{F(ly - 10)}\" width=\"12\" height=\"12\" fill=\"{Hue(rings[k])}\"/><text x=\"{F(38 + k * 300)}\" y=\"{F(ly)}\">{label}</text>");
            }

            sb.AppendLine(FormattableString.Invariant($"<text x=\"20\" y=\"{ly + 22}\">Grey: the robot's body (collision model) and the twin's table. Dashed: the wrist's path. Numbers: viewpoints in order. The camera sits {o.MountPosition.X * 100:0} cm ahead of and {o.MountPosition.Z * 100:0} cm above the wrist joint, looking {o.MountPitchDown * 180 / MathF.PI:0.0}° below the wrist (the twin's mount; --camera-mount changes it).</text>"));
            sb.AppendLine(FormattableString.Invariant($"<text x=\"20\" y=\"{ly + 40}\">Every pose and path is checked against the collision model with the camera on the wrist and the floor raised to the objects' top; RobotHost checks every command again.</text>"));
            sb.AppendLine("</svg>");
            File.WriteAllText(path, sb.ToString());
        }
    }
}
