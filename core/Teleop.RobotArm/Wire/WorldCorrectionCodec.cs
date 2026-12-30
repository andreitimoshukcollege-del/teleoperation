using System;
using System.Buffers.Binary;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.Wire
{
    /// <summary>What the live scan last changed about one thing of the simulated table (docs/adr/0041).</summary>
    public readonly struct WorldCorrection : IEquatable<WorldCorrection>
    {
        public readonly byte Id;

        /// <summary>One more with every correction carried out, over 255 back to 0. 0 at first: none yet, and the two below say nothing.</summary>
        public readonly byte Counter;

        /// <summary><see cref="Teleop.Core.Types.SceneCorrectionKind"/> of the last one.</summary>
        public readonly byte Kind;

        /// <summary><see cref="Teleop.Core.Types.SceneCorrectionReason"/> of the last one.</summary>
        public readonly byte Reason;

        public WorldCorrection(byte id, byte counter, byte kind, byte reason)
        {
            Id = id;
            Counter = counter;
            Kind = kind;
            Reason = reason;
        }

        public bool Equals(WorldCorrection other) => Id == other.Id && Counter == other.Counter && Kind == other.Kind && Reason == other.Reason;
        public override bool Equals(object obj) => obj is WorldCorrection other && Equals(other);
        public override int GetHashCode() => Id | Counter << 8 | Kind << 16 | Reason << 24;
    }

    /// <summary>
    /// 0x94, RobotHost → headset on the joint port, beside the world frames (<see cref="WorldCodec"/>): which things jump because the live
    /// scan put them right, so the headset can tell that from a thing that moves (docs/adr/0041). Little-endian, 8 + 4 n bytes: tag,
    /// version, uint16 n (1 to <see cref="MaxThings"/>), uint32 number of the world frame from which it holds, then per thing uint8 id,
    /// uint8 counter, uint8 kind, uint8 reason. Every thing is listed each time, so a lost datagram costs nothing. Sent before that frame,
    /// with the three after it, and once a second. Allocation-free.
    /// </summary>
    public static class WorldCorrectionCodec
    {
        public const byte Tag = 0x94;
        public const byte Version = 1;
        public const int HeaderBytes = 8;
        public const int EntryBytes = 4;
        public const int MaxThings = 32;

        public static bool TryEncode(uint fromFrame, ReadOnlySpan<WorldCorrection> things, Span<byte> output, out int written)
        {
            written = 0;
            int size = HeaderBytes + EntryBytes * things.Length;
            if (things.Length < 1 || things.Length > MaxThings || output.Length < size) return false;
            output[0] = Tag;
            output[1] = Version;
            BinaryPrimitives.WriteUInt16LittleEndian(output.Slice(2), (ushort)things.Length);
            BinaryPrimitives.WriteUInt32LittleEndian(output.Slice(4), fromFrame);
            for (int i = 0; i < things.Length; i++)
            {
                Span<byte> at = output.Slice(HeaderBytes + EntryBytes * i);
                at[0] = things[i].Id;
                at[1] = things[i].Counter;
                at[2] = things[i].Kind;
                at[3] = things[i].Reason;
            }

            written = size;
            return true;
        }

        public static bool TryDecode(ReadOnlySpan<byte> source, out uint fromFrame, Span<WorldCorrection> things, out int count)
        {
            fromFrame = 0;
            count = 0;
            if (source.Length < HeaderBytes || source[0] != Tag || source[1] != Version) return false;
            int n = BinaryPrimitives.ReadUInt16LittleEndian(source.Slice(2));
            if (n < 1 || n > MaxThings || n > things.Length || source.Length != HeaderBytes + EntryBytes * n) return false;
            fromFrame = BinaryPrimitives.ReadUInt32LittleEndian(source.Slice(4));
            for (int i = 0; i < n; i++)
            {
                ReadOnlySpan<byte> at = source.Slice(HeaderBytes + EntryBytes * i);
                things[i] = new WorldCorrection(at[0], at[1], at[2], at[3]);
            }

            count = n;
            return true;
        }
    }
}
