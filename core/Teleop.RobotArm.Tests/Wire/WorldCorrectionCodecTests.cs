using System;
using Teleop.RobotArm.Wire;
using Xunit;

namespace Teleop.RobotArm.Tests.Wire
{
    public class WorldCorrectionCodecTests
    {
        [Fact]
        public void TheBytes_AreTheDocumentedOnes()
        {
            var output = new byte[JointDatagram.MaxBytes];
            var things = new[] { new WorldCorrection(3, 255, 1, 2), new WorldCorrection(7, 0, 0, 0) };
            Assert.True(WorldCorrectionCodec.TryEncode(0x01020304, things, output, out int n));
            Assert.Equal(new byte[] { 0x94, 1, 2, 0, 4, 3, 2, 1, 3, 255, 1, 2, 7, 0, 0, 0 }, output.AsSpan(0, n).ToArray());
        }

        [Fact]
        public void AWholeTable_FitsOneDatagram_AndComesBack()
        {
            var things = new WorldCorrection[WorldCorrectionCodec.MaxThings];
            for (int i = 0; i < things.Length; i++) things[i] = new WorldCorrection((byte)(i + 1), (byte)(i * 9), (byte)(i % 6), (byte)(i % 7));
            var output = new byte[JointDatagram.MaxBytes];
            Assert.True(WorldCorrectionCodec.TryEncode(uint.MaxValue, things, output, out int n));
            var back = new WorldCorrection[WorldCorrectionCodec.MaxThings];
            Assert.True(WorldCorrectionCodec.TryDecode(output.AsSpan(0, n), out uint from, back, out int count));
            Assert.Equal((uint.MaxValue, things.Length), (from, count));
            Assert.Equal(things, back);
        }

        [Fact]
        public void WhatIsNotOne_IsRefused()
        {
            var output = new byte[JointDatagram.MaxBytes];
            Assert.False(WorldCorrectionCodec.TryEncode(1, default, output, out _));
            Assert.False(WorldCorrectionCodec.TryEncode(1, new WorldCorrection[33], output, out _));
            Assert.False(WorldCorrectionCodec.TryEncode(1, new WorldCorrection[2], new byte[15], out _));
            Assert.True(WorldCorrectionCodec.TryEncode(1, new WorldCorrection[2], output, out int n));
            var back = new WorldCorrection[2];
            Assert.False(WorldCorrectionCodec.TryDecode(output.AsSpan(0, n - 1), out _, back, out _));
            Assert.False(WorldCorrectionCodec.TryDecode(output.AsSpan(0, n + 1), out _, back, out _));
            Assert.False(WorldCorrectionCodec.TryDecode(output.AsSpan(0, n), out _, new WorldCorrection[1], out _));
            Assert.False(WorldCorrectionCodec.TryDecode(default, out _, back, out _));
            output[1] = 2;
            Assert.False(WorldCorrectionCodec.TryDecode(output.AsSpan(0, n), out _, back, out _));
        }

        [Fact]
        public void Allocates_Nothing()
        {
            var things = new WorldCorrection[8];
            var output = new byte[JointDatagram.MaxBytes];
            WorldCorrectionCodec.TryEncode(1, things, output, out int n);
            WorldCorrectionCodec.TryDecode(output.AsSpan(0, n), out _, things, out _);
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 1000; i++)
            {
                WorldCorrectionCodec.TryEncode((uint)i, things, output, out n);
                WorldCorrectionCodec.TryDecode(output.AsSpan(0, n), out _, things, out _);
            }

            Assert.Equal(before, GC.GetAllocatedBytesForCurrentThread());
        }
    }
}
