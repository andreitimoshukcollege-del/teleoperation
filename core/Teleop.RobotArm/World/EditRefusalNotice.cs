using System;
using System.Collections.Generic;
using Teleop.RobotArm.Wire;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.World
{
    /// <summary>
    /// Why the simulation did not do what the operator asked by hand, in the label's words, for <see cref="ShownSeconds"/> from
    /// when the refusal is first seen (docs/adr/0041). Told each frame what was asked and what RobotHost's status answers. Each
    /// edit is answered once; a new one clears the words, and so does leaving the scan's world. No clock of its own, and no
    /// allocation: the words are constants.
    /// </summary>
    public sealed class EditRefusalNotice
    {
        public const double ShownSeconds = 3.0;

        // Each must stand on one line of the label's pill at the letter size of SIMULATION: 288 mm, about 20 capitals.
        public const string ArmInTheWay = "THE ARM IS IN THE WAY";
        public const string SomethingThere = "SOMETHING IS THERE";
        public const string OffTheTable = "THAT'S OFF THE TABLE";
        public const string ArmTouches = "THE ARM TOUCHES IT";
        public const string RobotOn = "THE ROBOT IS ON";
        public const string NotReady = "NOT READY YET";
        public const string Fixed = "THIS ONE CAN'T MOVE";
        public const string NotPossible = "NOT POSSIBLE";
        public const string NoAnswer = "NO ANSWER";
        public const string NoResetArmInTheWay = "NO RESET: ARM IN WAY";
        public const string NoResetArmTouches = "NO RESET: ARM IS ON IT";
        public const string NoReset = "NO RESET";

        /// <summary>Every text <see cref="Text"/> can be, for the check that each fits its pill.</summary>
        public static IReadOnlyList<string> AllTexts { get; } = Array.AsReadOnly(new[]
        {
            ArmInTheWay, SomethingThere, OffTheTable, ArmTouches, RobotOn, NotReady, Fixed, NotPossible, NoAnswer, NoResetArmInTheWay, NoResetArmTouches, NoReset,
        });

        private uint _edit;
        private bool _answered = true, _gaveUp;
        private long _since;

        /// <summary>What to show now; empty when nothing was refused.</summary>
        public string Text { get; private set; } = "";

        /// <param name="inScanWorld">Whether the scan drawn is the simulation's world.</param>
        /// <param name="op">What the last edit asked for.</param>
        /// <param name="asked">The last edit's sequence; 0 before any.</param>
        /// <param name="answered">The sequence RobotHost's status answers, which may be one of an earlier start of the app.</param>
        /// <param name="outcome">That answer: 0 applied, else why not.</param>
        /// <param name="robotOff">Whether the same status says edits are allowed, which is so with the robot off.</param>
        /// <param name="timedOut">The last edit that got no answer in time; 0 none.</param>
        /// <param name="now">The caller's clock, <paramref name="ticksPerSecond"/> a second.</param>
        public void Update(bool inScanWorld, WorldEditOp op, uint asked, uint answered, byte outcome, bool robotOff, uint timedOut, long now, long ticksPerSecond)
        {
            if (!inScanWorld)
            {
                // Whatever was asked before or outside the scan's world is not this label's business.
                _edit = asked;
                _answered = true;
                Text = "";
                return;
            }

            if (asked != _edit)
            {
                _edit = asked;
                _answered = _gaveUp = false;
                Text = "";
            }

            if (!_answered && answered == asked)
            {
                _answered = true;
                string words = Words(op, outcome, robotOff);
                if (!(_gaveUp && words == NoAnswer)) Show(words, now); // said already
            }
            else if (!_answered && !_gaveUp && timedOut == asked)
            {
                _gaveUp = true; // a late answer still counts
                Show(NoAnswer, now);
            }

            if (Text.Length > 0 && now - _since >= ShownSeconds * ticksPerSecond) Text = "";
        }

        /// <summary>The words for one answer (RobotHost's <c>PlaceOutcome</c>); empty when it was done. Outcome 7 (busy) is RobotHost's
        /// answer both while the robot is on and while its world has not started: only <paramref name="robotOff"/> tells them apart.</summary>
        public static string Words(WorldEditOp op, byte outcome, bool robotOff)
        {
            if (outcome == 0) return "";
            if (outcome == 9) return NoAnswer;
            if (op == WorldEditOp.ResetLayout) return outcome == 1 ? NoResetArmInTheWay : outcome == 6 ? NoResetArmTouches : NoReset;
            switch (outcome)
            {
                case 1: return ArmInTheWay;
                case 2: return SomethingThere;
                case 3: return OffTheTable;
                case 5: return Fixed;
                case 6: return ArmTouches;
                case 7: return robotOff ? NotReady : RobotOn;
                default: return NotPossible;
            }
        }

        private void Show(string words, long now)
        {
            Text = words;
            _since = now;
        }
    }
}
