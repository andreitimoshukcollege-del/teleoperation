using System;
using Teleop.Core.Contracts;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.Operator
{
    /// <summary>
    /// One joint command to the robot and, beside it, to the simulated copy (docs/adr/0041 section 8): the same encoded bytes, the robot's
    /// link first. Nothing the copy's link does reaches the robot's: what it throws is swallowed, a refusal is counted, and the next command
    /// goes out as if nothing had been. The caller encodes once. Both transports must return at once from a send, as the UDP ones do.
    /// Not thread-safe; allocation-free.
    /// </summary>
    public sealed class CommandFan
    {
        private readonly ITransport _robot;
        private readonly ITransport? _copy;

        /// <param name="robot">The robot's link, as the app sends on it today.</param>
        /// <param name="copy">The copy's link; null when no copy is configured.</param>
        public CommandFan(ITransport robot, ITransport? copy)
        {
            _robot = robot ?? throw new ArgumentNullException(nameof(robot));
            _copy = copy;
        }

        /// <summary>Commands given to the robot's link, and those of them it answered with false (its queue full, or lost in an emulated network).</summary>
        public long RobotSent { get; private set; }

        public long RobotRefused { get; private set; }

        /// <summary>Commands the copy's link took, those it answered with false, and those it threw at.</summary>
        public long CopySent { get; private set; }

        public long CopyRefused { get; private set; }

        public long CopyThrew { get; private set; }

        /// <summary>Whether the copy's link took the last command.</summary>
        public bool CopyTookLast { get; private set; }

        /// <summary>
        /// Sends one encoded command (<see cref="Wire.JointCommandCodec"/>) to the robot and, when <paramref name="commandCopy"/>, then to the
        /// copy. The answer, and an exception, are the robot's link's own, as without a copy. A command the robot's link answered with false
        /// goes to the copy all the same: the two links lose their datagrams each for itself.
        /// </summary>
        public bool Send(ReadOnlySpan<byte> encoded, long now, bool commandCopy)
        {
            CopyTookLast = false;
            bool sent = _robot.Send(encoded, now);
            RobotSent++;
            if (!sent) RobotRefused++;
            if (!commandCopy || _copy == null) return sent;
            try
            {
                CopyTookLast = _copy.Send(encoded, now);
                if (CopyTookLast) CopySent++;
                else CopyRefused++;
            }
            catch (Exception)
            {
                CopyThrew++;
            }

            return sent;
        }
    }
}
