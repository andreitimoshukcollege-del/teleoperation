using System;
using Teleop.RobotArm.Power;
using Teleop.RobotArm.Wire;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.Operator
{
    /// <summary>Where the simulated copy stands beside the robot (docs/adr/0041 section 8).</summary>
    public enum BesideStage : byte
    {
        /// <summary>No copy is configured: everything as without this class.</summary>
        None = 0,

        /// <summary>The copy isn't beside the robot yet; <see cref="BesideRobot.Text"/> says why.</summary>
        Waiting = 1,

        /// <summary>Both are commanded and the copy is drawn.</summary>
        Together = 2,

        /// <summary>The copy's frames stopped while it was drawn.</summary>
        Lost = 3,

        /// <summary>The robot takes no commands, so the copy gets none either.</summary>
        RobotFirst = 4,
    }

    /// <summary>What a link knows of its host in this frame; the names are those of the headset's joint link.</summary>
    public struct BesideHost
    {
        /// <summary>The link's clock is in step with the host's.</summary>
        public bool Synced;

        /// <summary>Since the last joint frame came; infinity before the first.</summary>
        public float SecondsSinceLastFrame;

        /// <summary>Whether joint commands may go now: motion is on and the host holds its arm.</summary>
        public bool MayCommand;

        /// <summary>Frames come, but no fresh servo reading.</summary>
        public bool BoardSilent;

        public OperatorArmState ArmPower;

        /// <summary>Why the last power request was refused; null or empty when there is nothing to say.</summary>
        public string? ArmPowerReasonText;

        /// <summary>The five arm joints below are measured, none of them only a commanded belief.</summary>
        public bool ArmMeasured;

        /// <summary>The newest measured joints, rad.</summary>
        public float BaseYaw, Proximal, Distal, WristPitch, WristRoll;

        /// <summary>The newest round trip to the host and back; 0 before the first.</summary>
        public float RoundTripSeconds;
    }

    /// <summary>What the copy's link knows of its simulated table in this frame.</summary>
    public struct BesideTable
    {
        /// <summary>A scanned table that runs in the simulation is drawn.</summary>
        public bool ScanWorldDrawn;

        /// <summary>Since the last frame of its things came; infinity before the first.</summary>
        public float SecondsSinceLastFrame;

        /// <summary>The live scan sees somebody at the real table.</summary>
        public bool Person;
    }

    /// <summary>
    /// Decides, once a frame, who is commanded, what is drawn and what is said while a simulated copy of the robot runs beside it
    /// (docs/adr/0041 section 8):
    /// <list type="bullet">
    /// <item>The robot's state wins. While it is off, parking, silent or refusing, the copy isn't commanded and the robot's reason is said.</item>
    /// <item>Together begins when both links are in step and fresh, both hosts take commands, the scanned table is drawn, and the copy's five
    /// arm joints are within <see cref="NearDegrees"/> of the robot's, all for <see cref="FirstHoldSeconds"/>; after it ended once,
    /// for <see cref="AgainHoldSeconds"/>.</item>
    /// <item>It ends when the copy's joint or world frames are missing for <see cref="CopyMissingSeconds"/>, when the copy's host takes
    /// no commands any more, or when the robot's state wins. Joints that differ don't end it: the copy hears each command sooner.</item>
    /// <item>Together, it says when the robot's arm stands still far from the copy's, or isn't measured and so not drawn. That changes
    /// words only: both are commanded and the copy is drawn as before. So does a refused OFF, whose reason is kept while the mode is Off.</item>
    /// <item>The operator's own pause is no fault of the robot: both arms hold still, so the two stay together.</item>
    /// </list>
    /// Nothing here goes to the robot, and the answer never changes what the robot is sent. No clock, no I/O; a frame allocates nothing (a
    /// text with a new reason of the robot's is made once).
    /// </summary>
    public sealed class BesideRobot
    {
        /// <summary>The copy's arm stands where the robot's is: each of the five joints at most this far off.</summary>
        public const double NearDegrees = 2;

        public const double FirstHoldSeconds = 0.5;
        public const double AgainHoldSeconds = 1;

        /// <summary>After this long without a joint frame or a world frame of the copy it is no longer drawn. For the robot's link it is what counts as fresh at the beginning.</summary>
        public const double CopyMissingSeconds = 0.3;

        /// <summary>After this long without a joint frame the robot doesn't answer.</summary>
        public const double RobotMissingSeconds = 1;

        /// <summary>A joint of the robot's this far from the copy's that stays within <see cref="StillDegrees"/> for <see cref="ElsewhereSeconds"/> stands elsewhere; one that only follows late moves.</summary>
        public const double FarDegrees = 10;

        public const double StillDegrees = 1;
        public const double ElsewhereSeconds = 2;

        /// <summary>
        /// What the robot does about a command is seen a round trip later, so that is waited for too, as it was measured when the joint
        /// began to stand apart. No more than this much of it: one answer that came very late must not keep the warning away.
        /// </summary>
        public const double RoundTripAtMostSeconds = 5;

        public const string NoConnectionText = "SIMULATION NOT BESIDE THE ROBOT YET: NO CONNECTION";
        public const string NoTableText = "SIMULATION NOT BESIDE THE ROBOT YET: NO SCANNED TABLE";
        public const string ArmOffText = "SIMULATION NOT BESIDE THE ROBOT YET: ITS ARM TAKES NO COMMANDS";
        public const string ArmElsewhereText = "SIMULATION NOT BESIDE THE ROBOT YET: ITS ARM IS NOT WHERE THE ROBOT'S IS";
        public const string LostText = "SIMULATION LOST: THE TABLE IS AS IT WAS LAST SEEN";
        public const string PersonText = "SOMEBODY IS AT THE TABLE: NOTHING IS PUT RIGHT NOW";
        public const string RealElsewhereText = "THE REAL ARM IS ELSEWHERE: LOOK AT THE FAINT ARM";
        public const string NotShownText = "THE REAL ARM IS NOT SHOWN: NO MEASUREMENT";
        public const string RealElsewherePersonText = RealElsewhereText + ". SOMEBODY IS AT THE TABLE";
        public const string NotShownPersonText = NotShownText + ". SOMEBODY IS AT THE TABLE";
        public const string RobotOffText = "ROBOT OFF";
        public const string RobotParkingText = "ROBOT PARKING";
        public const string RobotSilentText = "ROBOT NOT ANSWERING";
        public const string RobotBoardText = "ROBOT NOT ANSWERING: ITS SERVO BOARD IS SILENT";
        public const string RobotConnectingText = "ROBOT CONNECTING";
        public const string RobotNotOffText = "ROBOT NOT OFF";
        public const string RobotRefusesText = "ROBOT TAKES NO COMMANDS";

        private const float NearRadians = (float)(NearDegrees * Math.PI / 180);
        private const float FarRadians = (float)(FarDegrees * Math.PI / 180), StillRadians = (float)(StillDegrees * Math.PI / 180);
        private const int Joints = 5;
        private readonly long _firstHold, _againHold, _ticksPerSecond;
        private readonly float[] _stoodAt = new float[Joints];
        private readonly long[] _elsewhereFrom = new long[Joints]; // when a far joint that stays still is said; long.MinValue: it isn't far
        private readonly bool _configured;
        private bool _holding, _wasTogether, _reasonPerson;
        private long _since;
        private string _waiting = NoConnectionText;
        private string? _reasonHead, _reason, _reasonText;

        /// <param name="copyConfigured">False: the stage is None for good.</param>
        public BesideRobot(bool copyConfigured, long ticksPerSecond)
        {
            if (ticksPerSecond <= 0) throw new ArgumentOutOfRangeException(nameof(ticksPerSecond));
            _configured = copyConfigured;
            _firstHold = (long)(FirstHoldSeconds * ticksPerSecond);
            _againHold = (long)(AgainHoldSeconds * ticksPerSecond);
            _ticksPerSecond = ticksPerSecond;
            Array.Fill(_elsewhereFrom, long.MinValue);
            Stage = copyConfigured ? BesideStage.Waiting : BesideStage.None;
            Text = copyConfigured ? NoConnectionText : null;
        }

        public BesideStage Stage { get; private set; }

        /// <summary>The commands sent from now on go to the copy too (<see cref="CommandFan.Send"/>).</summary>
        public bool CommandCopy => Stage == BesideStage.Together;

        /// <summary>The solid arm and the things are the copy's; false: today's view, the predicted arm, and things where they were last.</summary>
        public bool DrawCopy => Stage == BesideStage.Together;

        /// <summary>The robot's newest reported pose is drawn faintly beside the copy's.</summary>
        public bool DrawFaintRobot { get; private set; }

        /// <summary>The robot's arm stands still far from the copy's: <see cref="RealElsewhereText"/> is said.</summary>
        public bool RealArmElsewhere { get; private set; }

        /// <summary>What to say, null when there is nothing.</summary>
        public string? Text { get; private set; }

        /// <summary>One display frame, after both links took in what had come and before a command is sent. <paramref name="mode"/> is the operator's own motion mode.</summary>
        public void Update(long now, OperatorMotionMode mode, in BesideHost robot, in BesideHost copy, in BesideTable table)
        {
            if (!_configured) return;
            string? robotSays = RobotSays(mode, robot);
            if (robotSays != null)
            {
                Set(BesideStage.RobotFirst, robotSays);
                return;
            }

            bool joints = copy.Synced && copy.SecondsSinceLastFrame <= CopyMissingSeconds;
            bool things = table.ScanWorldDrawn && table.SecondsSinceLastFrame <= CopyMissingSeconds;
            bool takes = Takes(mode, copy);
            if (Stage == BesideStage.Together)
            {
                if (!joints || !things) Set(BesideStage.Lost, LostText);
                else if (!takes) Set(BesideStage.Waiting, _waiting = ArmOffText);
                else Draw(now, mode, robot, copy, table);
                return;
            }

            string? missing = !joints ? NoConnectionText : !things ? NoTableText : !takes ? ArmOffText : !Near(robot, copy) ? ArmElsewhereText : null;
            if (missing == null && robot.SecondsSinceLastFrame <= CopyMissingSeconds)
            {
                if (!_holding) (_holding, _since) = (true, now);
                if (now - _since >= (_wasTogether ? _againHold : _firstHold))
                {
                    _wasTogether = true;
                    Stage = BesideStage.Together;
                    Draw(now, mode, robot, copy, table);
                    return;
                }
            }
            else
            {
                _holding = false;
            }

            // Lost is said until the copy is back or something else stands in the way; in the hold the last word stays.
            if (missing != null) _waiting = missing;
            bool lost = Stage == BesideStage.Lost && (missing == null || !joints || !things);
            Set(lost ? BesideStage.Lost : BesideStage.Waiting, lost ? LostText : _waiting, _holding);
        }

        private void Draw(long now, OperatorMotionMode mode, in BesideHost robot, in BesideHost copy, in BesideTable table)
        {
            DrawFaintRobot = robot.ArmMeasured;
            RealArmElsewhere = robot.ArmMeasured && StandsElsewhere(now, robot, copy);
            Text = !robot.ArmMeasured ? (table.Person ? NotShownPersonText : NotShownText)
                : RealArmElsewhere ? (table.Person ? RealElsewherePersonText : RealElsewhereText)
                : mode == OperatorMotionMode.Off && !string.IsNullOrEmpty(robot.ArmPowerReasonText) ? With(RobotNotOffText, robot.ArmPowerReasonText, table.Person)
                : table.Person ? PersonText : null;
        }

        private bool StandsElsewhere(long now, in BesideHost robot, in BesideHost copy)
        {
            double late = robot.RoundTripSeconds > 0 ? Math.Min(robot.RoundTripSeconds, RoundTripAtMostSeconds) : 0;
            long from = now + (long)((ElsewhereSeconds + late) * _ticksPerSecond);

            // Every joint is looked at, so that each one's time goes on.
            bool any = JointStandsElsewhere(0, now, from, robot.BaseYaw, copy.BaseYaw);
            any |= JointStandsElsewhere(1, now, from, robot.Proximal, copy.Proximal);
            any |= JointStandsElsewhere(2, now, from, robot.Distal, copy.Distal);
            any |= JointStandsElsewhere(3, now, from, robot.WristPitch, copy.WristPitch);
            any |= JointStandsElsewhere(4, now, from, robot.WristRoll, copy.WristRoll);
            return any;
        }

        // Not a number is far from everything, and stands still.
        private bool JointStandsElsewhere(int joint, long now, long from, float robot, float copy)
        {
            if (Math.Abs(robot - copy) <= FarRadians)
            {
                _elsewhereFrom[joint] = long.MinValue;
                return false;
            }

            bool still = robot.Equals(_stoodAt[joint]) || Math.Abs(robot - _stoodAt[joint]) <= StillRadians;
            if (_elsewhereFrom[joint] == long.MinValue || !still) (_stoodAt[joint], _elsewhereFrom[joint]) = (robot, from);
            return now >= _elsewhereFrom[joint];
        }

        private void Set(BesideStage stage, string text, bool holding = false)
        {
            (Stage, Text, _holding, DrawFaintRobot, RealArmElsewhere) = (stage, text, holding, false, false);
            Array.Fill(_elsewhereFrom, long.MinValue);
        }

        /// <summary>The robot's own reason why the copy isn't commanded either; null when it holds and answers.</summary>
        private string? RobotSays(OperatorMotionMode mode, in BesideHost robot)
        {
            if (!(robot.SecondsSinceLastFrame <= RobotMissingSeconds)) return RobotSilentText;
            if (robot.BoardSilent) return RobotBoardText;
            if (robot.ArmPower == OperatorArmState.Parking) return RobotParkingText;
            if (robot.ArmPower == OperatorArmState.Relaxed) return With(RobotOffText, robot.ArmPowerReasonText);
            if (!robot.Synced) return RobotConnectingText;
            if (!Takes(mode, robot)) return With(RobotRefusesText, robot.ArmPowerReasonText);
            return null;
        }

        /// <summary>Whether a host would take a command: with motion on what its link says, else that its arm isn't parking or relaxed.</summary>
        private static bool Takes(OperatorMotionMode mode, in BesideHost host) =>
            mode == OperatorMotionMode.On ? host.MayCommand : host.ArmPower != OperatorArmState.Parking && host.ArmPower != OperatorArmState.Relaxed;

        private static bool Near(in BesideHost a, in BesideHost b) => a.ArmMeasured && b.ArmMeasured && Near(a.BaseYaw, b.BaseYaw)
            && Near(a.Proximal, b.Proximal) && Near(a.Distal, b.Distal) && Near(a.WristPitch, b.WristPitch) && Near(a.WristRoll, b.WristRoll);

        // Not a number is not near.
        private static bool Near(float a, float b) => Math.Abs(a - b) <= NearRadians;

        private string With(string head, string? reason, bool person = false)
        {
            if (string.IsNullOrEmpty(reason)) return head;
            if (!ReferenceEquals(head, _reasonHead) || reason != _reason || person != _reasonPerson)
            {
                (_reasonHead, _reason, _reasonPerson) = (head, reason, person);
                _reasonText = head + ": " + reason!.ToUpperInvariant() + (person ? ". SOMEBODY IS AT THE TABLE" : "");
            }

            return _reasonText!;
        }
    }
}
