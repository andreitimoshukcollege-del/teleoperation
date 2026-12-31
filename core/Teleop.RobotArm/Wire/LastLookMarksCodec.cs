using System;
using System.Buffers.Binary;
using System.Numerics;
using Teleop.Core.Types;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.Wire
{
    /// <summary>A thing whose real place differs much from the simulated one, and the real place.</summary>
    public readonly struct LastLookMark
    {
        public readonly byte Id;

        /// <summary>In the robot's root frame, for the thing's own frame: as the world state's poses.</summary>
        public readonly Pose Real;

        public LastLookMark(byte id, in Pose real)
        {
            Id = id;
            Real = real;
        }
    }

    /// <summary>
    /// The second message of 0x98 (<see cref="LastLookCodec"/>), version 2, sent right after each of version 1: the things that a person or
    /// the arm holds or moves while the real ones are elsewhere (docs/adr/0041 section 10, "mark"). An own message, because version 1's length
    /// is checked exactly: an app that knows only version 1 reads that one as before and drops this one. Little-endian, 7 + 29 n bytes: tag,
    /// version, uint32 sequence, uint8 n (0 to <see cref="MaxMarks"/>), then per thing uint8 id, float32 x, y, z in metres and
    /// float32 w, x, y, z of its turn. Whole each time, also with none. Allocation-free.
    /// </summary>
    public static class LastLookMarksCodec
    {
        public const byte Tag = LastLookCodec.Tag;
        public const byte Version = 2;
        public const int HeaderBytes = 7;
        public const int EntryBytes = 29;
        public const int MaxMarks = 8;

        public static bool TryEncode(uint sequence, ReadOnlySpan<LastLookMark> marks, Span<byte> output, out int written)
        {
            written = 0;
            int size = HeaderBytes + EntryBytes * marks.Length;
            if (marks.Length > MaxMarks || output.Length < size) return false;
            output[0] = Tag;
            output[1] = Version;
            BinaryPrimitives.WriteUInt32LittleEndian(output.Slice(2), sequence);
            output[6] = (byte)marks.Length;
            for (int i = 0; i < marks.Length; i++)
            {
                Span<byte> at = output.Slice(HeaderBytes + EntryBytes * i, EntryBytes);
                Vector3 p = marks[i].Real.Position;
                Quaternion q = marks[i].Real.Rotation;
                at[0] = marks[i].Id;
                Write(at, 0, p.X);
                Write(at, 1, p.Y);
                Write(at, 2, p.Z);
                Write(at, 3, q.W);
                Write(at, 4, q.X);
                Write(at, 5, q.Y);
                Write(at, 6, q.Z);
            }

            written = size;
            return true;
        }

        public static bool TryDecode(ReadOnlySpan<byte> source, out uint sequence, Span<LastLookMark> marks, out int count)
        {
            sequence = 0;
            count = 0;
            if (source.Length < HeaderBytes || source[0] != Tag || source[1] != Version) return false;
            int n = source[6];
            if (n > MaxMarks || n > marks.Length || source.Length != HeaderBytes + EntryBytes * n) return false;
            for (int i = 0; i < n; i++)
            {
                ReadOnlySpan<byte> at = source.Slice(HeaderBytes + EntryBytes * i, EntryBytes);
                float sum = 0;
                for (int k = 0; k < 7; k++) sum += Math.Abs(Read(at, k));
                if (float.IsNaN(sum) || float.IsInfinity(sum)) return false;
                marks[i] = new LastLookMark(at[0], new Pose(new Vector3(Read(at, 0), Read(at, 1), Read(at, 2)),
                    new Quaternion(Read(at, 4), Read(at, 5), Read(at, 6), Read(at, 3))));
            }

            sequence = BinaryPrimitives.ReadUInt32LittleEndian(source.Slice(2));
            count = n;
            return true;
        }

        private static void Write(Span<byte> entry, int index, float value) =>
            BinaryPrimitives.WriteInt32LittleEndian(entry.Slice(1 + 4 * index), BitConverter.SingleToInt32Bits(value));

        private static float Read(ReadOnlySpan<byte> entry, int index) =>
            BitConverter.Int32BitsToSingle(BinaryPrimitives.ReadInt32LittleEndian(entry.Slice(1 + 4 * index)));
    }
}
