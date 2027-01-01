using Teleop.RobotArm.Wire;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.Power
{
    /// <summary>What the power button and the hand's line say about the arm.</summary>
    public enum ArmPowerSaying : byte
    {
        /// <summary>Off, on a robot without arm power: nothing more is known of it.</summary>
        Off = 0,
        Relaxed,
        Parking,

        /// <summary>The OFF was refused, or ended with the arm holding: the reason is said.</summary>
        NotOff,

        /// <summary>A request went out less than <see cref="ArmPowerWords.AnswerSeconds"/> ago.</summary>
        Asking,

        /// <summary>The robot's state is not known.</summary>
        NoAnswer,

        /// <summary>Off, nothing asked, and the arm holds itself with its torque on.</summary>
        Holding,
        Paused,
        Starting,
        On,
    }

    /// <summary>
    /// The words for the arm's power (docs/adr/0023 decision 5). "ROBOT OFF" is said only when the robot
    /// reported that it is relaxed, or has no arm power to report.
    /// </summary>
    public static class ArmPowerWords
    {
        /// <summary>A request without an answer for longer than this: the state is not known.</summary>
        public const double AnswerSeconds = 1;

        public static ArmPowerSaying Of(OperatorArmPower power, long now)
        {
            if (power.Mode == OperatorMotionMode.On) return power.MayCommand(now) ? ArmPowerSaying.On : ArmPowerSaying.Starting;
            if (power.Mode == OperatorMotionMode.Paused) return ArmPowerSaying.Paused;
            OperatorArmState state = power.RobotState(now);
            if (state == OperatorArmState.Parking) return ArmPowerSaying.Parking;
            if (state == OperatorArmState.Relaxed) return ArmPowerSaying.Relaxed;
            if (state == OperatorArmState.Unknown) return ArmPowerSaying.NoAnswer; // before a kept reason: the arm may have let go since
            if (power.Reason != ArmPowerReason.None) return ArmPowerSaying.NotOff;
            if (power.UnansweredFor(AnswerSeconds, now)) return ArmPowerSaying.NoAnswer;
            return power.RequestPending ? ArmPowerSaying.Asking : ArmPowerSaying.Holding;
        }

        /// <summary>The first line of the button, and the first word of the hand's line but for <see cref="ArmPowerSaying.Starting"/>.</summary>
        public static string Head(ArmPowerSaying saying)
        {
            switch (saying)
            {
                case ArmPowerSaying.On: return "ROBOT ON";
                case ArmPowerSaying.Starting: return "STARTING";
                case ArmPowerSaying.Paused: return "PAUSED";
                case ArmPowerSaying.Parking: return "PARKING";
                case ArmPowerSaying.NotOff: return "ROBOT NOT OFF";
                case ArmPowerSaying.Asking:
                case ArmPowerSaying.NoAnswer: return "ROBOT OFF?";
                case ArmPowerSaying.Holding: return "ARM HOLDING";
                default: return "ROBOT OFF";
            }
        }

        /// <summary>The button's second line. In mode Off a press always means ON, and every line but the parking's says so. Parking and a reason make a new string: call it when something changed, not every frame.</summary>
        /// <param name="reason">Why the robot is not off.</param>
        /// <param name="offReason">Why it was turned off without the button; empty otherwise.</param>
        public static string Line(ArmPowerSaying saying, string reason, string offReason, int remainingDeg)
        {
            switch (saying)
            {
                case ArmPowerSaying.On: return "press to park and relax";
                case ArmPowerSaying.Starting: return "torque on…";
                case ArmPowerSaying.Paused: return "press to start · torque held";
                case ArmPowerSaying.Parking: return remainingDeg + "° to the rest pose";
                case ArmPowerSaying.Relaxed: return (offReason.Length > 0 ? offReason : "relaxed") + " · press to start";
                case ArmPowerSaying.NotOff: return reason + " · press to start";
                case ArmPowerSaying.Asking: return "waiting for the answer · press to start";
                case ArmPowerSaying.NoAnswer: return "no answer · press to start";
                default: return "press to start";
            }
        }
    }
}
