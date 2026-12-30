using System;
using System.Collections.Generic;
using Teleop.Core.Contracts;
using Teleop.Core.Transport;
using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Wire;
using Xunit;

namespace Teleop.RobotArm.Tests.Operator
{
    /// <summary>The robot gets the same bytes at the same moments whatever the copy's link does (docs/adr/0041 section 8, gate P1).</summary>
    public class CommandFanTests
    {
        private const long Tps = 1_000_000;
        private const int Commands = 4000;

        /// <summary>A transport that keeps what it was given, with the ticks, and passes it on to a seeded emulated network.</summary>
        private sealed class Recorder : ITransport
        {
            private readonly EmulatedTransport _net;
            private readonly Func<int, bool> _throws, _silent;
            private readonly List<string>? _order;
            private readonly string _name;
            private int _calls;

            public Recorder(string name, ulong seed, List<string>? order = null, Func<int, bool>? throws = null, Func<int, bool>? silent = null)
            {
                Assert.True(NetworkProfileCatalog.TryResolveImpairments("150ms-20j-0.5loss", Tps, out INetworkImpairment[] impairments, out _));
                _net = new EmulatedTransport(new LoopbackTransport(256, 512), impairments, seed, maxInFlight: 512);
                (_name, _order, _throws, _silent) = (name, order, throws ?? (_ => false), silent ?? (_ => false));
            }

            public List<(long Ticks, string Bytes)> Given { get; } = new List<(long, string)>();
            public List<(long Ticks, string Bytes)> Arrived { get; } = new List<(long, string)>();
            public int MaxPayloadBytes => 256;

            public bool Send(ReadOnlySpan<byte> payload, long nowTicks)
            {
                int call = _calls++;
                _order?.Add(_name);
                Given.Add((nowTicks, Convert.ToHexString(payload)));
                if (_throws(call)) throw new InvalidOperationException("the link is gone");
                return !_silent(call) && _net.Send(payload, nowTicks);
            }

            public bool TryReceive(long nowTicks, Span<byte> buffer, out int bytesWritten, out long arrivalTicks) =>
                _net.TryReceive(nowTicks, buffer, out bytesWritten, out arrivalTicks);

            public void Drain(long now)
            {
                Span<byte> buffer = stackalloc byte[256];
                while (TryReceive(now, buffer, out int n, out long arrival)) Arrived.Add((arrival, Convert.ToHexString(buffer.Slice(0, n))));
            }

            public void Reset() => _net.Reset();
        }

        /// <summary>One scripted hand at 48 commands a second over a manual clock.</summary>
        private static (Recorder Robot, CommandFan Fan) Drive(Recorder? copy, bool commandCopy, List<string>? order = null)
        {
            var robot = new Recorder("robot", seed: 7, order);
            var fan = new CommandFan(robot, copy);
            var targets = new JointTarget[5];
            var buffer = new byte[JointDatagram.MaxBytes];
            for (int i = 0; i < Commands; i++)
            {
                long now = 1000 + i * (Tps / 48);
                for (int j = 0; j < targets.Length; j++) targets[j] = new JointTarget((byte)(j + 1), (float)Math.Sin(i * 0.01 + j), 1f);
                Assert.True(JointCommandCodec.TryEncode((uint)i, now, targets, buffer, out int n));
                fan.Send(buffer.AsSpan(0, n), now, commandCopy);
                robot.Drain(now);
                copy?.Drain(now);
            }

            return (robot, fan);
        }

        [Fact]
        public void TheRobotGetsTheSameBytesAtTheSameTicksWhateverTheCopyDoes()
        {
            Recorder alone = Drive(null, commandCopy: false).Robot;
            Assert.Equal(Commands, alone.Given.Count);
            Assert.True(alone.Arrived.Count > Commands * 0.9 && alone.Arrived.Count < Commands);

            void Same(Recorder robot)
            {
                Assert.Equal(alone.Given, robot.Given);
                Assert.Equal(alone.Arrived, robot.Arrived);
            }

            var on = new Recorder("copy", 21);
            Same(Drive(on, true).Robot);
            Assert.Equal(alone.Given, on.Given);

            var off = new Recorder("copy", 21);
            Same(Drive(off, false).Robot);
            Assert.Empty(off.Given);

            (Recorder robot, CommandFan fan) = Drive(new Recorder("copy", 21, throws: _ => true), true);
            Same(robot);
            Assert.Equal((Commands, 0, Commands), ((int)fan.RobotSent, (int)fan.CopySent, (int)fan.CopyThrew));

            (robot, fan) = Drive(new Recorder("copy", 21, silent: i => i >= Commands / 2), true);
            Same(robot);
            Assert.True(fan.CopyRefused >= Commands / 2);
            Assert.Equal(Commands, fan.CopySent + fan.CopyRefused);
            Assert.False(fan.CopyTookLast);
        }

        [Fact]
        public void TheRobotIsFirstEveryTime()
        {
            var order = new List<string>();
            Drive(new Recorder("copy", 21, order), true, order);
            Assert.Equal(2 * Commands, order.Count);
            for (int i = 0; i < order.Count; i++) Assert.Equal(i % 2 == 0 ? "robot" : "copy", order[i]);
        }

        [Fact]
        public void ACommandTheRobotsLinkRefusedGoesToTheCopyAllTheSame()
        {
            var copy = new Recorder("copy", 21);
            var fan = new CommandFan(new Recorder("robot", 7, silent: _ => true), copy);
            Assert.False(fan.Send(new byte[] { 1, 2 }, 5, commandCopy: true));
            Assert.Single(copy.Given);
            Assert.Equal((1, 1), ((int)fan.RobotSent, (int)fan.RobotRefused));
        }

        [Fact]
        public void WhatTheRobotsLinkThrowsComesThroughAsWithoutACopy()
        {
            var copy = new Recorder("copy", 21);
            var fan = new CommandFan(new Recorder("robot", 7, throws: _ => true), copy);
            Assert.Throws<InvalidOperationException>(() => fan.Send(new byte[] { 1 }, 5, commandCopy: true));
            Assert.Empty(copy.Given);
        }

        [Fact]
        public void ASendAllocatesNothing()
        {
            var fan = new CommandFan(new LoopbackTransport(256, 4), new LoopbackTransport(256, 4));
            var bytes = new byte[40];
            for (int i = 0; i < 100; i++) fan.Send(bytes, i, true);
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 1000; i++) fan.Send(bytes, i, true);
            Assert.Equal(before, GC.GetAllocatedBytesForCurrentThread());
        }
    }
}
