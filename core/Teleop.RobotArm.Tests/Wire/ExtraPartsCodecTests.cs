using System;
using System.Linq;
using Teleop.RobotArm.Wire;
using Xunit;

namespace Teleop.RobotArm.Tests.Wire
{
    public class ExtraPartsCodecTests
    {
        private static readonly byte[] Sha = Enumerable.Range(1, 32).Select(i => (byte)i).ToArray();

        [Fact]
        public void TheBytes_AreTheDocumentedOnes()
        {
            var output = new byte[JointDatagram.MaxBytes];
            Assert.True(ExtraPartsCodec.TryEncode(0x01020304, new[] { new ExtraPart(200, 7, true, 0x0A0B0C0D, Sha) }, output, out int n));
            byte[] expected = new byte[] { 0x97, 1, 1, 0, 4, 3, 2, 1, 200, 7, 1, 0, 0x0D, 0x0C, 0x0B, 0x0A }.Concat(Sha).ToArray();
            Assert.Equal(expected, output.AsSpan(0, n).ToArray());
        }

        [Fact]
        public void AFullList_FitsOneDatagram_AndComesBack_AndSoDoesAnEmptyOne()
        {
            Assert.Equal(6, ExtraPartsCodec.MaxParts);
            ExtraPart[] parts = List(6);
            var output = new byte[JointDatagram.MaxBytes];
            Assert.True(ExtraPartsCodec.TryEncode(uint.MaxValue, parts, output, out int n));
            var back = new ExtraPart[6];
            Assert.True(ExtraPartsCodec.TryDecode(output.AsSpan(0, n), out uint list, back, out int count));
            Assert.Equal((uint.MaxValue, 6), (list, count));
            Assert.Equal(parts, back);
            var sha = new byte[32];
            back[0].CopySha256To(sha);
            Assert.Equal(Sha, sha);

            Assert.True(ExtraPartsCodec.TryEncode(5, default, output, out n));
            Assert.Equal(8, n);
            Assert.True(ExtraPartsCodec.TryDecode(output.AsSpan(0, n), out list, default, out count));
            Assert.Equal((5u, 0), (list, count));
        }

        [Fact]
        public void WhatIsNotOne_IsRefused()
        {
            var output = new byte[1024];
            Assert.False(ExtraPartsCodec.TryEncode(1, List(7), output, out _));
            Assert.False(ExtraPartsCodec.TryEncode(1, List(1), new byte[47], out _));
            Assert.False(ExtraPartsCodec.TryEncode(1, new[] { new ExtraPart(199, 0, true, 1, Sha) }, output, out _));
            Assert.False(ExtraPartsCodec.TryEncode(1, new[] { new ExtraPart(255, 0, true, 1, Sha) }, output, out _));
            Assert.False(ExtraPartsCodec.TryEncode(1, new[] { new ExtraPart(200, 0, true, 0, Sha) }, output, out _));
            Assert.False(ExtraPartsCodec.TryEncode(1, new[] { List(1)[0], List(1)[0] }, output, out _));

            Assert.True(ExtraPartsCodec.TryEncode(1, List(2), output, out int n));
            var back = new ExtraPart[6];
            Assert.False(ExtraPartsCodec.TryDecode(output.AsSpan(0, n - 1), out _, back, out _));
            Assert.False(ExtraPartsCodec.TryDecode(output.AsSpan(0, n + 1), out _, back, out _));
            Assert.False(ExtraPartsCodec.TryDecode(output.AsSpan(0, n), out _, new ExtraPart[1], out _));
            Assert.False(ExtraPartsCodec.TryDecode(default, out _, back, out _));
            foreach ((int at, byte value) in new (int, byte)[] { (0, 0x94), (1, 2), (2, 3), (8, 199), (8, 255), (8, 201), (10, 2), (11, 1) })
            {
                byte[] bad = output.AsSpan(0, n).ToArray();
                bad[at] = value;
                Assert.False(ExtraPartsCodec.TryDecode(bad, out _, back, out _), $"byte {at} = {value}");
            }

            output.AsSpan(12, 4).Clear();
            Assert.False(ExtraPartsCodec.TryDecode(output.AsSpan(0, n), out _, back, out int count));
            Assert.Equal(0, count);
        }

        [Fact]
        public void Allocates_Nothing()
        {
            ExtraPart[] parts = List(6);
            var output = new byte[JointDatagram.MaxBytes];
            ExtraPartsCodec.TryEncode(1, parts, output, out int n);
            ExtraPartsCodec.TryDecode(output.AsSpan(0, n), out _, parts, out _);
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 1000; i++)
            {
                ExtraPartsCodec.TryEncode((uint)i, parts, output, out n);
                ExtraPartsCodec.TryDecode(output.AsSpan(0, n), out _, parts, out _);
            }

            Assert.Equal(before, GC.GetAllocatedBytesForCurrentThread());
        }

        private static ExtraPart[] List(int n) =>
            Enumerable.Range(0, n).Select(i => new ExtraPart((byte)(200 + i), (byte)i, i % 2 == 0, 1000u + (uint)i, Sha)).ToArray();
    }
}
