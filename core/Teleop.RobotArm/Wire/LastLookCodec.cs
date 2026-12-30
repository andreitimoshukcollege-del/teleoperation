using System;
using System.Buffers.Binary;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.Wire
{
    /// <summary>What RobotHost knows of the live scan (docs/adr/0041 section 12).</summary>
    public enum LiveScanStage : byte
    {
        /// <summary>No report has come yet.</summary>
        Starting = 0,

        /// <summary>Reports come.</summary>
        Looking = 1,

        /// <summary>None came for a while, or the live scan has gone.</summary>
        Stopped = 2,
    }

    /// <summary>What is known now of one thing's place on the real table.</summary>
    public readonly struct LastLookThing : IEquatable<LastLookThing>
    {
        public readonly byte Id;

        /// <summary>The live scan sees where the real thing is or that it is gone, or it hasn't yet been without that for long.</summary>
        public readonly bool Known;

        /// <summary>It was moved in practice and is not where the real thing was last known to be.</summary>
        public readonly bool MovedInPractice;

        public LastLookThing(byte id, bool known, bool movedInPractice)
        {
            Id = id;
            Known = known;
            MovedInPractice = movedInPractice;
        }

        public bool Equals(LastLookThing other) => Id == other.Id && Known == other.Known && MovedInPractice == other.MovedInPractice;
        public override bool Equals(object obj) => obj is LastLookThing other && Equals(other);
        public override int GetHashCode() => Id | (Known ? 256 : 0) | (MovedInPractice ? 512 : 0);
    }

    /// <summary>
    /// 0x98, RobotHost → headset on the joint port, only with <c>--live-reports</c>: how old the last look at the real table is, and of
    /// which things the real place is known (docs/adr/0041 section 12). Little-endian, 14 + 2 n bytes: tag, version, uint8
    /// <see cref="LiveScanStage"/>, uint8 flags (bit 0: a person is over the real table), uint32 sequence, uint32 age of the newest picture
    /// at the moment of sending in ms, uint16 n (0 to <see cref="MaxThings"/>), then per thing uint8 id and uint8 flags (bit 0: known,
    /// bit 1: moved in practice). Whole each time, so a lost datagram costs nothing. Allocation-free.
    /// </summary>
    public static class LastLookCodec
    {
        public const byte Tag = 0x98;
        public const byte Version = 1;
        public const int HeaderBytes = 14;
        public const int EntryBytes = 2;
        public const int MaxThings = 64;
        private const byte PersonFlag = 1, KnownFlag = 1, MovedFlag = 2;

        public static bool TryEncode(LiveScanStage stage, bool person, uint sequence, uint ageMs, ReadOnlySpan<LastLookThing> things, Span<byte> output, out int written)
        {
            written = 0;
            int size = HeaderBytes + EntryBytes * things.Length;
            if (stage > LiveScanStage.Stopped || things.Length > MaxThings || output.Length < size) return false;
            output[0] = Tag;
            output[1] = Version;
            output[2] = (byte)stage;
            output[3] = person ? PersonFlag : (byte)0;
            BinaryPrimitives.WriteUInt32LittleEndian(output.Slice(4), sequence);
            BinaryPrimitives.WriteUInt32LittleEndian(output.Slice(8), ageMs);
            BinaryPrimitives.WriteUInt16LittleEndian(output.Slice(12), (ushort)things.Length);
            for (int i = 0; i < things.Length; i++)
            {
                output[HeaderBytes + EntryBytes * i] = things[i].Id;
                output[HeaderBytes + EntryBytes * i + 1] = (byte)((things[i].Known ? KnownFlag : 0) | (things[i].MovedInPractice ? MovedFlag : 0));
            }

            written = size;
            return true;
        }

        public static bool TryDecode(ReadOnlySpan<byte> source, out LiveScanStage stage, out bool person, out uint sequence, out uint ageMs,
            Span<LastLookThing> things, out int count)
        {
            stage = LiveScanStage.Starting;
            person = false;
            sequence = ageMs = 0;
            count = 0;
            if (source.Length < HeaderBytes || source[0] != Tag || source[1] != Version || source[2] > (byte)LiveScanStage.Stopped) return false;
            int n = BinaryPrimitives.ReadUInt16LittleEndian(source.Slice(12));
            if (n > MaxThings || n > things.Length || source.Length != HeaderBytes + EntryBytes * n) return false;
            stage = (LiveScanStage)source[2];
            person = (source[3] & PersonFlag) != 0;
            sequence = BinaryPrimitives.ReadUInt32LittleEndian(source.Slice(4));
            ageMs = BinaryPrimitives.ReadUInt32LittleEndian(source.Slice(8));
            for (int i = 0; i < n; i++)
            {
                byte flags = source[HeaderBytes + EntryBytes * i + 1];
                things[i] = new LastLookThing(source[HeaderBytes + EntryBytes * i], (flags & KnownFlag) != 0, (flags & MovedFlag) != 0);
            }

            count = n;
            return true;
        }
    }
}
