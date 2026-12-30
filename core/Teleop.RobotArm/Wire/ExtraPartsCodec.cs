using System;
using System.Buffers.Binary;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.Wire
{
    /// <summary>A thing the live scan has added to the simulated table, and the file with its shape (docs/adr/0041 section 11).</summary>
    public readonly struct ExtraPart : IEquatable<ExtraPart>
    {
        /// <summary>Its id in the world frames, <see cref="ExtraPartsCodec.MinId"/> to <see cref="ExtraPartsCodec.MaxId"/>.</summary>
        public readonly byte Id;

        /// <summary>Another one when the id has another file (the rough hull, then the finished part).</summary>
        public readonly byte Revision;

        /// <summary>It is in the simulation now. One that is not keeps its file and isn't drawn.</summary>
        public readonly bool Present;

        /// <summary>
        /// It isn't in the simulation, because it may be a known thing that is missing: only its outline is drawn, where the file has it.
        /// Never together with <see cref="Present"/>.
        /// </summary>
        public readonly bool Maybe;

        /// <summary>The file's size, bytes; never 0.</summary>
        public readonly uint Bytes;

        /// <summary>The file's name on the scan port (<see cref="ReconChunkCodec"/>): its sha256's first 8 bytes, little-endian.</summary>
        public readonly ulong Key;

        private readonly ulong _sha1, _sha2, _sha3;

        /// <param name="sha256">The whole file's, 32 bytes.</param>
        public ExtraPart(byte id, byte revision, bool present, uint bytes, ReadOnlySpan<byte> sha256, bool maybe = false)
        {
            if (sha256.Length != ExtraPartsCodec.Sha256Bytes) throw new ArgumentException("a sha256 is 32 bytes", nameof(sha256));
            Id = id;
            Revision = revision;
            Present = present;
            Maybe = maybe;
            Bytes = bytes;
            Key = BinaryPrimitives.ReadUInt64LittleEndian(sha256);
            _sha1 = BinaryPrimitives.ReadUInt64LittleEndian(sha256.Slice(8));
            _sha2 = BinaryPrimitives.ReadUInt64LittleEndian(sha256.Slice(16));
            _sha3 = BinaryPrimitives.ReadUInt64LittleEndian(sha256.Slice(24));
        }

        /// <summary>Writes the file's sha256, 32 bytes.</summary>
        public void CopySha256To(Span<byte> output)
        {
            BinaryPrimitives.WriteUInt64LittleEndian(output, Key);
            BinaryPrimitives.WriteUInt64LittleEndian(output.Slice(8), _sha1);
            BinaryPrimitives.WriteUInt64LittleEndian(output.Slice(16), _sha2);
            BinaryPrimitives.WriteUInt64LittleEndian(output.Slice(24), _sha3);
        }

        /// <summary>The same file, whatever the id says about it.</summary>
        public bool SameFile(in ExtraPart other) =>
            Bytes == other.Bytes && Key == other.Key && _sha1 == other._sha1 && _sha2 == other._sha2 && _sha3 == other._sha3;

        public bool Equals(ExtraPart other) => Id == other.Id && Revision == other.Revision && Present == other.Present && Maybe == other.Maybe && SameFile(other);
        public override bool Equals(object obj) => obj is ExtraPart other && Equals(other);
        public override int GetHashCode() => (Id | Revision << 8 | (Present ? 1 << 16 : 0) | (Maybe ? 1 << 17 : 0)) ^ Key.GetHashCode();
    }

    /// <summary>
    /// 0x97, RobotHost → headset on the joint port: the things the live scan has added beside the scan's own parts, each with a small
    /// <c>.tscan</c> of one part on the scan port (docs/adr/0041 section 11). Little-endian, 8 + 40 n bytes: tag, version, uint16 n (0 to
    /// <see cref="MaxParts"/>), uint32 number of the list (one more with every change), then per part uint8 id, uint8 revision, uint8
    /// flags (bit 0: in the simulation now; bit 1: not in it, draw its outline where the file has it; never both), uint8 0, uint32 size of the file, its 32-byte sha256. Every part is listed again once a
    /// second, so a lost datagram costs nothing. More than <see cref="MaxParts"/> come in several datagrams with the same list number:
    /// the receiver merges by id, and a part goes only when an entry says it isn't there, never because a datagram doesn't list it.
    /// Refused: an id outside the range or twice, an unknown flag, both flags, an empty file. Allocation-free.
    /// </summary>
    public static class ExtraPartsCodec
    {
        public const byte Tag = 0x97;
        public const byte Version = 1;
        public const int HeaderBytes = 8;
        public const int EntryBytes = 40;
        public const int Sha256Bytes = 32;
        public const byte MinId = 200;
        public const byte MaxId = 254;

        /// <summary>6: what the joint port's budget holds. Eight would need 328 bytes, and every receive buffer there has 256.</summary>
        public const int MaxParts = (JointDatagram.MaxBytes - HeaderBytes) / EntryBytes;

        private const byte PresentFlag = 1, MaybeFlag = 2;

        public static bool TryEncode(uint list, ReadOnlySpan<ExtraPart> parts, Span<byte> output, out int written)
        {
            written = 0;
            int size = HeaderBytes + EntryBytes * parts.Length;
            if (parts.Length > MaxParts || output.Length < size) return false;
            for (int i = 0; i < parts.Length; i++)
            {
                if (!Valid(parts, i)) return false;
            }

            output[0] = Tag;
            output[1] = Version;
            BinaryPrimitives.WriteUInt16LittleEndian(output.Slice(2), (ushort)parts.Length);
            BinaryPrimitives.WriteUInt32LittleEndian(output.Slice(4), list);
            for (int i = 0; i < parts.Length; i++)
            {
                Span<byte> at = output.Slice(HeaderBytes + EntryBytes * i, EntryBytes);
                at[0] = parts[i].Id;
                at[1] = parts[i].Revision;
                at[2] = (byte)((parts[i].Present ? PresentFlag : 0) | (parts[i].Maybe ? MaybeFlag : 0));
                at[3] = 0;
                BinaryPrimitives.WriteUInt32LittleEndian(at.Slice(4), parts[i].Bytes);
                parts[i].CopySha256To(at.Slice(8));
            }

            written = size;
            return true;
        }

        /// <summary>False leaves <paramref name="parts"/> undefined and <paramref name="count"/> 0.</summary>
        public static bool TryDecode(ReadOnlySpan<byte> source, out uint list, Span<ExtraPart> parts, out int count)
        {
            list = 0;
            count = 0;
            if (source.Length < HeaderBytes || source[0] != Tag || source[1] != Version) return false;
            int n = BinaryPrimitives.ReadUInt16LittleEndian(source.Slice(2));
            if (n > MaxParts || n > parts.Length || source.Length != HeaderBytes + EntryBytes * n) return false;
            for (int i = 0; i < n; i++)
            {
                ReadOnlySpan<byte> at = source.Slice(HeaderBytes + EntryBytes * i, EntryBytes);
                if ((at[2] & ~(PresentFlag | MaybeFlag)) != 0 || at[3] != 0) return false;
                parts[i] = new ExtraPart(at[0], at[1], (at[2] & PresentFlag) != 0, BinaryPrimitives.ReadUInt32LittleEndian(at.Slice(4)), at.Slice(8), (at[2] & MaybeFlag) != 0);
                if (!Valid(parts, i)) return false;
            }

            list = BinaryPrimitives.ReadUInt32LittleEndian(source.Slice(4));
            count = n;
            return true;
        }

        private static bool Valid(ReadOnlySpan<ExtraPart> parts, int index)
        {
            byte id = parts[index].Id;
            if (id < MinId || id > MaxId || parts[index].Bytes == 0 || (parts[index].Present && parts[index].Maybe)) return false;
            for (int i = 0; i < index; i++)
            {
                if (parts[i].Id == id) return false;
            }

            return true;
        }
    }
}
