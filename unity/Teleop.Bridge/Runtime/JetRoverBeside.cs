using System;
using System.Globalization;
using System.Net;
using Teleop.Core.Contracts;
using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;
using UnityEngine;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.Bridge
{
    /// <summary>
    /// The simulated copy beside the robot (docs/adr/0041 section 8), as the app has it: the copy's joint link, and
    /// <see cref="BesideRobot"/> and <see cref="CommandFan"/> asked once a frame. Only an adapter: who is commanded, what is drawn and
    /// what is said is theirs. Nothing that fails on the copy's side reaches the caller. It exists only while a copy is configured.
    /// </summary>
    public sealed class JetRoverBeside
    {
        private const double LogEverySeconds = 5;
        private readonly JetRoverJointStateLink _robot;
        private readonly OperatorSideControls _controls;
        private readonly CommandFan _fan;
        private readonly BesideRobot _rules;
        private readonly long _tps;
        private long _posesSeen, _posesAt = long.MinValue, _loggedAt = long.MinValue;
        private BesideStage _said = BesideStage.None;

        /// <param name="controls">Those of the world, on the copy's side channels; this writes what they say and whether the things stand still.</param>
        public JetRoverBeside(ITransport robotTransport, JetRoverJointStateLink robot, ITransport copyTransport, JetRoverJointStateLink copy,
            OperatorSideControls controls, long ticksPerSecond)
        {
            _robot = robot ?? throw new ArgumentNullException(nameof(robot));
            Copy = copy ?? throw new ArgumentNullException(nameof(copy));
            _controls = controls ?? throw new ArgumentNullException(nameof(controls));
            _fan = new CommandFan(robotTransport, copyTransport);
            _rules = new BesideRobot(true, ticksPerSecond);
            _tps = ticksPerSecond;
            controls.RecordSide = robot.Side;
            Tell();
        }

        public JetRoverJointStateLink Copy { get; }

        /// <summary>The solid arm and the things are the copy's; false: the predicted arm of the robot, and things where they were last.</summary>
        public bool DrawCopy => _rules.DrawCopy;

        /// <summary>The robot's newest reported pose is drawn faintly beside it.</summary>
        public bool DrawFaintRobot => _rules.DrawFaintRobot;

        public BesideStage Stage => _rules.Stage;
        public string Text => _rules.Text;

        /// <summary>One frame, after the robot's link had its own <c>Tick</c> and before a command is sent. If anything of the copy throws, the copy is lost and gets no command.</summary>
        public void Step(long now, JetRoverMotionMode mode)
        {
            BesideHost robot = default, copy = default; // what stays if something throws: a copy that is not in step, so it is lost
            BesideTable table = default;
            try
            {
                _controls.ClearRealPlaces(); // before anything of the copy, or the outlines of the last good frame would stay
                robot = _robot.ForBeside(now);
                Copy.Tick(now);
                TakeMarks(now);
                long poses = _controls.World != null ? _controls.World.PosesApplied : 0;
                if (poses != _posesSeen) (_posesSeen, _posesAt) = (poses, now);
                table = new BesideTable
                {
                    ScanWorldDrawn = _controls.InScanWorld,
                    SecondsSinceLastFrame = _posesAt == long.MinValue ? float.PositiveInfinity : (now - _posesAt) / (float)_tps,
                    Person = Copy.Side.LastLook.Person,
                };
                copy = Copy.ForBeside(now); // last: only a copy of which nothing threw is in step
            }
            catch (Exception e)
            {
                Failed("its frame", e, now);
            }

            _rules.Update(now, JetRoverJointStateLink.ToWire(mode), robot, copy, table);
            try
            {
                Tell();
            }
            catch (Exception e)
            {
                Failed("what it says", e, now);
                _rules.Update(now, JetRoverJointStateLink.ToWire(mode), robot, default, default);
            }
        }

        /// <summary>One encoded command: the robot first, then, while both are together, the copy. The caller tells the robot's link of it, then this one.</summary>
        public void Send(ReadOnlySpan<byte> encoded, long now) => _fan.Send(encoded, now, _rules.CommandCopy);

        /// <summary>The copy's link hears of the last command only if it took it.</summary>
        public void OnJointCommandSent(long now, ReadOnlySpan<JointTarget> targets)
        {
            if (!_fan.CopyTookLast) return;
            try
            {
                Copy.OnJointCommandSent(now, targets);
            }
            catch (Exception e)
            {
                Failed("its link after a command", e, now);
            }
        }

        public void SetMotionMode(JetRoverMotionMode mode, long now)
        {
            try
            {
                Copy.SetMotionMode(mode, now);
            }
            catch (Exception e)
            {
                Failed("its motion mode", e, now);
            }
        }

        /// <summary>The app is going: the copy hears it too, after the robot.</summary>
        public void FlushOperatorMessage(long now, int copies)
        {
            try
            {
                Copy.FlushOperatorMessage(now, copies);
            }
            catch (Exception e)
            {
                Failed("its last message", e, now);
            }
        }

        /// <summary>Something of the copy threw. Said in the log at most every few seconds; the robot's frame goes on.</summary>
        public void Failed(string what, Exception e, long now)
        {
            if (_loggedAt != long.MinValue && now - _loggedAt < LogEverySeconds * _tps) return;
            _loggedAt = now;
            Debug.LogError($"[beside] the simulated copy: {what}: {e.Message}");
        }

        /// <summary>The things to be outlined at their real places this frame: those the copy's host marks in its last look.</summary>
        private void TakeMarks(long now)
        {
            foreach (RealElsewhere mark in Copy.Side.LastLook.Marks(now, _tps)) _controls.AddRealPlace(mark.Id, mark.Real);
        }

        private void Tell()
        {
            _controls.BesideText = _rules.Text;
            _controls.BesideLost = _rules.Stage == BesideStage.Lost || _rules.RealArmElsewhere;
            _controls.BesideTogether = _rules.Stage == BesideStage.Together;
            _controls.ThingsStill = !_rules.DrawCopy;
            if (_rules.Stage == _said) return;
            _said = _rules.Stage;
            Debug.Log($"[beside] {_said}{(_rules.Text != null ? ": " + _rules.Text : "")}; commands sent {_fan.RobotSent}, to the copy {_fan.CopySent}");
        }

        // --- the config's CopyHost -------------------------------------------------------------------------------------------

        public const int DefaultPortBase = 6000;

        /// <summary>The joint port is this far above a RobotHost's port base.</summary>
        public const int JointPortOffset = 2;

        public const string NoAddressText = "SIMULATION NOT USED: COPYHOST IS NO ADDRESS";
        public const string SameHostText = "SIMULATION NOT USED: COPYHOST IS THE ROBOT'S OWN ADDRESS";
        public const string FailedText = "SIMULATION NOT USED: ITS LINK COULD NOT BE OPENED";

        /// <summary>
        /// Reads <c>address</c> or <c>address:port base</c>. False with <paramref name="refused"/> null: empty, no copy. False with a
        /// text: refused, because it can't be read or is one of <paramref name="robot"/>'s addresses with its joint port.
        /// </summary>
        public static bool TryReadHost(string copyHost, IPAddress[] robot, int robotJointPort, out IPAddress address, out int jointPort, out string refused)
        {
            address = null;
            jointPort = 0;
            refused = null;
            string text = copyHost != null ? copyHost.Trim() : "";
            if (text.Length == 0) return false;
            int colon = text.IndexOf(':');
            int portBase = DefaultPortBase;
            string host = colon < 0 ? text : text.Substring(0, colon);
            // Four numbers: IPAddress takes "5" for an address too.
            if (host.Split('.').Length != 4 || !IPAddress.TryParse(host, out address) ||
                (colon >= 0 && !int.TryParse(text.Substring(colon + 1), NumberStyles.None, CultureInfo.InvariantCulture, out portBase)) ||
                portBase < 1 || portBase > 65535 - JointPortOffset)
            {
                address = null;
                refused = NoAddressText;
                return false;
            }

            jointPort = portBase + JointPortOffset;
            if (jointPort != robotJointPort) return true;
            foreach (IPAddress one in robot)
            {
                if (one == null || !(one.Equals(address) || (IPAddress.IsLoopback(one) && IPAddress.IsLoopback(address)))) continue;
                address = null;
                refused = SameHostText;
                return false;
            }

            return true;
        }
    }
}
