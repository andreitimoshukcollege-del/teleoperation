using System;

// C# 9: block-scoped namespace only. File-scoped namespaces (namespace X;) are C# 10
// and will not compile in Unity 2022.3.
namespace Teleop.Core.Reconstruction
{
    /// <summary>
    /// Whether a scan's joint calibration agrees with the app's robot profile (docs/adr/0040 amendment 3, item 6). The scan
    /// placed its surfaces with forward kinematics from <see cref="ReconScanJoint.EffectiveZeroDegrees"/>; the app draws the
    /// arm from its own profile's zero. A difference above the tolerance draws the arm centimetres off the scanned surfaces,
    /// so the headset warns. Pure: the host passes its profile's zeros.
    /// </summary>
    public readonly struct ReconScanJointCheck
    {
        /// <summary>Item 6's threshold.</summary>
        public const float DefaultToleranceDegrees = 0.5f;

        private ReconScanJointCheck(int worstMotorId, string worstRole, float worstDifferenceDegrees, int jointsOver,
            int jointsMissing)
        {
            WorstMotorId = worstMotorId;
            WorstRole = worstRole;
            WorstDifferenceDegrees = worstDifferenceDegrees;
            JointsOver = jointsOver;
            JointsMissing = jointsMissing;
        }

        /// <summary>The joint with the largest difference, or -1 when the scan has no joint the app knows.</summary>
        public int WorstMotorId { get; }

        public string WorstRole { get; }

        /// <summary>The scan's effective zero minus the app's, for <see cref="WorstMotorId"/>, in degrees.</summary>
        public float WorstDifferenceDegrees { get; }

        /// <summary>Joints whose difference is above the tolerance.</summary>
        public int JointsOver { get; }

        /// <summary>Scan joints whose motor id is not in the app's profile.</summary>
        public int JointsMissing { get; }

        /// <summary>True when the headset should warn: a joint over the tolerance, or one the app does not know.</summary>
        public bool ShouldWarn => JointsOver > 0 || JointsMissing > 0;

        /// <summary>
        /// Compare every scan joint with the app's zero for the same motor id. <paramref name="appMotorIds"/> and
        /// <paramref name="appZeroDegrees"/> are parallel: the app profile's motors and their <c>zeroOffsetRadians</c> in
        /// degrees.
        /// </summary>
        public static ReconScanJointCheck Compare(ReconScan scan, ReadOnlySpan<int> appMotorIds, ReadOnlySpan<float> appZeroDegrees,
            float toleranceDegrees = DefaultToleranceDegrees)
        {
            if (scan == null)
            {
                throw new ArgumentNullException(nameof(scan));
            }

            if (appMotorIds.Length != appZeroDegrees.Length)
            {
                throw new ArgumentException("motor ids and zeros differ in length");
            }

            int worstMotor = -1;
            string worstRole = "";
            float worst = 0f;
            int over = 0;
            int missing = 0;
            foreach (ReconScanJoint joint in scan.Joints)
            {
                int k = appMotorIds.IndexOf(joint.MotorId);
                if (k < 0)
                {
                    missing++;
                    continue;
                }

                float difference = joint.EffectiveZeroDegrees - appZeroDegrees[k];
                if (Math.Abs(difference) > toleranceDegrees)
                {
                    over++;
                }

                if (worstMotor < 0 || Math.Abs(difference) > Math.Abs(worst))
                {
                    worstMotor = joint.MotorId;
                    worstRole = joint.Role;
                    worst = difference;
                }
            }

            return new ReconScanJointCheck(worstMotor, worstRole, worst, over, missing);
        }
    }
}
