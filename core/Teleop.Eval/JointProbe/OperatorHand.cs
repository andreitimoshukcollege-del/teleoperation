using System;
using System.Collections.Generic;
using System.Numerics;
using Teleop.RobotArm.Collision;
using Teleop.RobotArm.Kinematics;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;

namespace Teleop.Eval.JointProbe
{
    /// <summary>
    /// An operator's hand that drives the JetRover as the headset app does (docs/adr/0041): each display frame the hand's pose goes
    /// through the app's own clutch (<see cref="ClutchMapping"/>, <see cref="WristRollMapping"/>) and its collision-aware IK
    /// (<see cref="ArmSolver"/>), and the joints go out at the app's rate. The settings are the app's, and they stand here only:
    /// a test compares them with <c>jetrover_connection.json</c>.
    /// </summary>
    internal sealed class OperatorHand
    {
        /// <summary>The app sets no frame rate; 72 Hz is the headset's own (docs/adr/0036), so every second frame sends.</summary>
        public const double FramesPerSecond = 72;
        public const double CommandsPerSecond = 48;
        public const float ClutchScale = 0.5f, MinHeightMeters = -0.05f, RollSign = 1f, RollLimitDegrees = 90f;

        /// <summary>The gripper is held closed: the pinch of the other hand.</summary>
        public const float GripperClosed = 1f;

        /// <summary>The app's own: 0 leaves the joint speed to the robot.</summary>
        public const float JointSpeed = 0f;

        private const float RollLimit = RollLimitDegrees * MathF.PI / 180f;
        private readonly RobotArmProfile _profile;
        private readonly Vector3 _from;
        private readonly float _fromPitch, _fromRoll;
        private readonly bool _elbowUp;
        private ClutchMapping _clutch;
        private ArmSolver _solver;
        private double _lastSend = double.NegativeInfinity;

        /// <summary>The operator pinches with the arm at <paramref name="start"/>; from there on the arm follows.</summary>
        public OperatorHand(in RobotArmProfile profile, in ArmPose start)
        {
            _profile = profile;
            _solver.Reset(profile, start);
            ArmPose at = _solver.LastPose;
            _fromPitch = at.Proximal + at.Distal + at.Wrist;
            _fromRoll = at.Roll;
            _elbowUp = at.Distal < 0;
            _clutch = new ClutchMapping(ClutchScale, MinHeightMeters, ArmKinematics.Forward(profile, at.BaseYaw, at.Proximal, at.Distal), _fromPitch);
            _clutch.Engage(profile, Vector3.Zero, 0f);
            _from = _clutch.Target;
        }

        /// <summary>One display frame with the hand where the arm's wrist should come to <paramref name="want"/> (x, y, z in m, pitch, roll in rad).</summary>
        public ArmSolution Frame(ReadOnlySpan<double> want)
        {
            var wrist = new Vector3((float)want[0], (float)want[1], (float)want[2]);
            _clutch.Update(_profile, (wrist - _from) / ClutchScale, (float)want[3] - _fromPitch);
            float roll = WristRollMapping.FromHandRollDelta(((float)want[4] - _fromRoll) * RollSign, 0f, _fromRoll, RollSign, RollLimit);
            return _solver.Solve(_profile, _clutch.Target, _clutch.Pitch, roll);
        }

        /// <summary>The pose the arm was asked for last.</summary>
        public ArmPose Last => _solver.LastPose;

        /// <summary>How far the arm may be asked to stay from the hand's own pose and still count as following it: m, rad.</summary>
        public const double FollowsMeters = 0.001, FollowsRadians = 0.02;

        /// <summary>How far the wrist that the arm is asked for lies from where the hand wants it, m. The clutch's own limits count too: a target it holds back is solved exactly.</summary>
        public double Aside(ReadOnlySpan<double> want)
        {
            Vector3 at = ArmKinematics.Forward(_profile, Last.BaseYaw, Last.Proximal, Last.Distal);
            return Math.Sqrt((at.X - want[0]) * (at.X - want[0]) + (at.Y - want[1]) * (at.Y - want[1]) + (at.Z - want[2]) * (at.Z - want[2]));
        }

        private bool Follows(ReadOnlySpan<double> want) => Aside(want) <= FollowsMeters
            && Math.Abs(Last.Proximal + Last.Distal + Last.Wrist - want[3]) <= FollowsRadians && Math.Abs(Last.Roll - want[4]) <= FollowsRadians;

        /// <summary>What keeps the arm from the pose <paramref name="want"/> that the hand asked for last.</summary>
        private string Why(in ArmSolution at, ReadOnlySpan<double> want)
        {
            if (want[2] < MinHeightMeters - FollowsMeters) return "height";
            if (Vector3.Distance(_clutch.Target, new Vector3((float)want[0], (float)want[1], (float)want[2])) > FollowsMeters) return "range";
            Span<float> wrist = stackalloc float[1];
            Vector3 to = _clutch.Target;
            ArmKinematics.TryInverse(_profile, to, _clutch.Pitch, out float yaw, out float proximal, out float distal, wrist, out bool clamped);
            if (_elbowUp) // TryInverse has the elbow below the line from shoulder to wrist: mirrored on it
            {
                proximal = 2 * MathF.Atan2(to.Z - _profile.BaseHeight, MathF.Sqrt(to.X * to.X + to.Y * to.Y)) - proximal;
                distal = -distal;
                wrist[0] = _clutch.Pitch - proximal - distal;
            }

            CollisionHit hit = ArmCollision.Check(_profile, _profile.Collision!, new ArmPose(yaw, proximal, distal, wrist[0], at.Pose.Roll));
            return clamped || hit.Kind == CollisionHitKind.JointLimit ? "range" : hit.Kind == CollisionHitKind.Floor ? "floor" : hit.IsHit ? "body" : "path";
        }

        /// <summary>Whether the frame at <paramref name="seconds"/> sends a command: no sooner after the last than the app's rate allows.</summary>
        public bool Sends(double seconds)
        {
            if (seconds - _lastSend < 1 / CommandsPerSecond) return false;
            _lastSend = seconds;
            return true;
        }

        /// <summary>The joint command for a frame's answer.</summary>
        public JointTarget[] Command(in ArmSolution at)
        {
            var targets = new JointTarget[_profile.JointCount];
            Span<float> wrist = stackalloc float[1];
            wrist[0] = at.Pose.Wrist;
            int n = ArmKinematics.MapAnglesToJointTargets(_profile, at.Pose.BaseYaw, at.Pose.Proximal, at.Pose.Distal, wrist, GripperClosed, at.Pose.Roll, targets);
            for (int i = 0; i < n; i++) targets[i] = new JointTarget(targets[i].MotorId, targets[i].Angle, JointSpeed);
            return targets.AsSpan(0, n).ToArray();
        }

        /// <summary>Where a path of knots (seconds, x, y, z, pitch, roll) wants the wrist at <paramref name="seconds"/>.</summary>
        public static double[] At(double[][] knots, double seconds)
        {
            int k = 1;
            while (k < knots.Length - 1 && knots[k][0] < seconds) k++;
            if (knots.Length == 1) k = 0;
            double[] b = knots[k], a = knots[Math.Max(0, k - 1)];
            double part = b[0] > a[0] ? Math.Clamp((seconds - a[0]) / (b[0] - a[0]), 0, 1) : 1;
            var at = new double[5];
            for (int i = 0; i < 5; i++) at[i] = a[i + 1] + (b[i + 1] - a[i + 1]) * part;
            return at;
        }

        /// <summary>What the arm would be sent for a whole path, and what stops it.</summary>
        public sealed class Track
        {
            /// <summary>For each command: seconds, then base, shoulder, elbow, wrist, roll (rad).</summary>
            public List<double[]> rows { get; set; } = new List<double[]>();

            /// <summary>The last frame whose answer was not the hand's pose exactly (the IK's status, which is Exact where the clutch held it back, and the time); null and -1 when there is none.</summary>
            public string? off { get; set; }
            public double off_s { get; set; } = -1;

            /// <summary>What stands in the way of the hand's own pose there: "range", "body", "floor", "height" (under the clutch's lowest
            /// wrist), or "path" (that pose is free, the way to it not).</summary>
            public string? off_why { get; set; }

            /// <summary>Every time during which the arm is not asked for the hand's pose, whatever the reason.</summary>
            public List<Span> aside { get; set; } = new List<Span>();

            public sealed class Span
            {
                public double from { get; set; }
                public double to { get; set; }

                /// <summary>The furthest the wrist is asked to stay away from the hand's, mm, and what keeps it at the first frame.</summary>
                public double mm { get; set; }
                public string why { get; set; } = "";
            }

            /// <summary>The first command RobotHost's own check would refuse; null when it lets all through.</summary>
            public string? refused { get; set; }
        }

        /// <summary>Runs a path without a robot: the commands, and RobotHost's own check of each (<see cref="OwnBodyCheck"/>).</summary>
        /// <remarks><paramref name="strict"/>: the arm stands at the first knot, and the first frame that is not the hand's pose ends it.</remarks>
        public static Track Run(in RobotArmProfile profile, in ArmPose start, double[][] knots, bool strict = false)
        {
            var hand = new OperatorHand(profile, start);
            var track = new Track();
            var poses = new List<ArmPose>();
            Track.Span? open = null;
            for (int frame = 0; frame / FramesPerSecond <= knots[^1][0] + 0.2; frame++)
            {
                double s = frame / FramesPerSecond;
                double[] want = At(knots, s);
                ArmSolution at = hand.Frame(want);
                if (!hand.Follows(want))
                {
                    if (open == null) track.aside.Add(open = new Track.Span { from = s, why = hand.Why(at, want) });
                    (open.to, open.mm) = (s, Math.Max(open.mm, 1000 * hand.Aside(want)));
                }
                else
                {
                    open = null;
                }

                if (open != null || at.Status != ArmSolveStatus.Exact || at.ReachClamped)
                {
                    (track.off, track.off_s, track.off_why) = (at.Status.ToString(), s, hand.Why(at, want));
                    if (strict) return track;
                }

                if (!hand.Sends(s)) continue;
                poses.Add(at.Pose);
                track.rows.Add(new double[] { s, at.Pose.BaseYaw, at.Pose.Proximal, at.Pose.Distal, at.Pose.Wrist, at.Pose.Roll });
            }

            track.refused = OwnBodyCheck.Refusal(profile, poses);
            return track;
        }
    }
}
