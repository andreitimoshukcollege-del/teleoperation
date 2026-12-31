using System;
using System.IO;
using Teleop.Core.Transport;
using Teleop.Core.Types;
using Teleop.Eval.Beside;
using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Wire;
using Xunit;

namespace Teleop.Eval.Tests.Beside
{
    /// <summary>What <c>beside-drive</c> reads, expects and hears; two real hosts are <c>robot/isaac/beside_drive_check.py</c>'s.</summary>
    public class BesideDriveTests
    {
        private const long Tps = 1_000_000;

        private static BesideDriveCommand.Options Parse(string text) => BesideDriveCommand.Options.Parse(("beside-drive " + text).Split(' '));

        [Theory]
        [InlineData("--robot 127.0.0.1:6502 --plan p --out o")] // whether there is a copy is said, never guessed
        [InlineData("--robot 127.0.0.1 --copy none --plan p --out o")]
        [InlineData("--robot 127.0.0.1:0 --copy none --plan p --out o")]
        [InlineData("--robot 127.0.0.1:6502 --copy none --plan p --out o --copy-mute-at 3")]
        [InlineData("--robot 127.0.0.1:6502 --copy none --plan p --out o --copy-network lan")]
        [InlineData("--robot 127.0.0.1:6502 --copy none --plan p --out o --settle -1")]
        [InlineData("--robot 127.0.0.1:6502 --copy none --plan p --out o --more")]
        public void WhatMakesNoSenseIsRefused(string text) => Assert.Throws<ArgumentException>(() => Parse(text));

        [Fact]
        public void TheQuietAfterAPushIsRead()
        {
            Assert.Equal(18, Parse("--robot 127.0.0.1:6502 --copy none --plan p --out o --quiet 18").Quiet);
            Assert.Equal(0, Parse("--robot 127.0.0.1:6502 --copy none --plan p --out o").Quiet);
        }

        [Fact]
        public void ANetworkNobodyKnowsIsBadUsage()
        {
            string plan = Path.GetTempFileName();
            File.WriteAllText(plan, "{\"pushes\":[{\"target\":1,\"way\":[[0,0,0,0,0,0]],\"push\":[[0,0,0,0,0,0]],\"back\":[[0,0,0,0,0,0]]}]}");
            try
            {
                Assert.Equal(BesideDriveCommand.BadUsage, BesideDriveCommand.Run(new[] { "beside-drive", "--robot", "127.0.0.1:6502", "--copy", "none", "--plan", plan, "--out", "o", "--robot-network", "nobody" }));
            }
            finally
            {
                File.Delete(plan);
            }
        }

        [Fact]
        public void WhatSomebodyMovesAtTheRealTableIsReadFromThePlan()
        {
            string plan = Path.GetTempFileName();
            File.WriteAllText(plan, "{\"pushes\":[{\"target\":1,\"way\":[[0,0,0,0,0,0]],\"push\":[[0,0,0,0,0,0]],\"back\":[[0,0,0,0,0,0]]}],"
                + "\"by_hand\":[{\"target\":4,\"real_id\":7,\"x\":0.3,\"y\":-0.1,\"turn_deg\":30,\"seconds\":1.5,\"quiet\":25}]}");
            try
            {
                BesideDriveCommand.DrivePlan.HandMove move = Assert.Single(BesideDriveCommand.DrivePlan.Load(plan).by_hand);
                Assert.Equal((4, 7, 0.3, -0.1, 30.0, 1.5, 25.0), (move.target, move.real_id, move.x, move.y, move.turn_deg, move.seconds, move.quiet));
            }
            finally
            {
                File.Delete(plan);
            }
        }

        [Fact]
        public void TogetherIsExpectedButForTheMuteAndTheWayBack()
        {
            BesideDriveCommand.Options o = Parse("--robot 127.0.0.1:6502 --copy 127.0.0.1:7502 --plan p --out o --copy-mute-at 3 --copy-mute-for 2");
            Assert.True(o.ShouldBeTogether(2.9));
            Assert.False(o.ShouldBeTogether(3));
            Assert.False(o.ShouldBeTogether(5 + BesideDriveCommand.BackWithinSeconds));
            Assert.True(o.ShouldBeTogether(5.1 + BesideDriveCommand.BackWithinSeconds));
            Assert.False(Parse("--robot 127.0.0.1:6502 --copy 127.0.0.1:7502 --plan p --out o --copy-mute-at 3").ShouldBeTogether(1e6));
            Assert.False(Parse("--robot 127.0.0.1:6502 --copy none --plan p --out o").ShouldBeTogether(1));
        }

        [Fact]
        public void AMutedLinkSendsNothingAndForgetsWhatCame()
        {
            var net = new LoopbackTransport(256, 8);
            var muted = new MutedTransport(net) { Muted = true };
            var buffer = new byte[256];
            Assert.False(muted.Send(new byte[] { 1 }, 0));
            Assert.False(net.TryReceive(0, buffer, out _, out _));
            net.Send(new byte[] { 2 }, 0);
            Assert.False(muted.TryReceive(0, buffer, out _, out _));
            muted.Muted = false;
            Assert.False(muted.TryReceive(0, buffer, out _, out _));
            Assert.True(muted.Send(new byte[] { 3 }, 0));
            Assert.True(muted.TryReceive(0, buffer, out int n, out _));
            Assert.Equal((1, 3), (n, (int)buffer[0]));
        }

        [Fact]
        public void TheEmulatedNetworkHoldsBothDirectionsBack()
        {
            Assert.True(NetworkProfileCatalog.TryResolveImpairments("50ms-5j", Tps, out var up, out _));
            Assert.True(NetworkProfileCatalog.TryResolveImpairments("50ms-5j", Tps, out var down, out _));
            var net = new BesideNetwork(new LoopbackTransport(256, 64), up, down, 1); // what leaves comes straight back in
            var buffer = new byte[256];
            Assert.True(net.Send(new byte[] { 7 }, 0));
            long there = -1;
            for (long t = 0; t < Tps && there < 0; t += Tps / 1000)
            {
                if (net.TryReceive(t, buffer, out _, out _)) there = t;
            }

            Assert.InRange(there, Tps * 30 / 1000, Tps * 200 / 1000);
        }

        [Fact]
        public void TheLinkHearsJointsTableAndPerson()
        {
            var up = new LoopbackTransport(256, 64);
            var link = new BesideLink(up, Tps, new[] { 1, 2, 3, 4, 5 });
            var buffer = new byte[256];
            Assert.True(float.IsPositiveInfinity(link.Host(0).SecondsSinceLastFrame));
            Assert.True(float.IsPositiveInfinity(link.Table(0).SecondsSinceLastFrame));
            var joints = new JointSample[5];
            for (int i = 0; i < 5; i++) joints[i] = new JointSample((byte)(i + 1), i * 0.1f, i != 4);
            Assert.True(JointStateCodec.TryEncode(1, 10, 9, 0, 0, Tps, joints, buffer, out int n));
            up.Send(buffer.AsSpan(0, n), 100);
            link.Tick(100);
            Assert.True(link.HasArm);
            BesideHost host = link.Host(100 + Tps / 10);
            Assert.False(host.ArmMeasured); // one is only a belief
            Assert.Equal(0.3f, host.WristPitch);
            Assert.InRange(host.SecondsSinceLastFrame, 0.09f, 0.11f);
            Assert.False(host.MayCommand);
            link.SetMode(OperatorMotionMode.On, 100);
            Assert.True(link.Host(200).MayCommand);
        }
    }
}
