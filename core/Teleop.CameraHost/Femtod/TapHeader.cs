using System.Buffers.Binary;

namespace Teleop.CameraHost.Femtod
{
    /// <summary>Why a tap header was refused (docs/femtod-protocol.md §3). Every refusal means the stream is out of step.</summary>
    internal enum TapHeaderError
    {
        None = 0,
        BadMagic,
        BadHeaderLength,
        BadFourcc,
        BadPayloadLength,
        BadSize,
    }

    /// <summary>
    /// The 32-byte header of one colour-tap message (docs/femtod-protocol.md §3), little-endian:
    /// <c>magic "FTP1" | u16 header_len | u16 flags | u16 width | u16 height | u32 seq | u64 capture_ns | u32 payload_len | fourcc "MJPG"</c>.
    /// A header longer than 32 bytes carries later fields the reader skips. Parsing and writing are allocation-free.
    /// The two test vectors in the protocol are pinned by <c>robot/femto/golden/femtod-tap-v1.json</c>.
    /// </summary>
    internal readonly struct TapHeader
    {
        /// <summary>The fixed part every header has.</summary>
        public const int Size = 32;

        /// <summary>
        /// The longest header accepted. The protocol leaves room for later fields but names no limit; a header_len beyond
        /// this is far more likely a stream out of step than a header, so it is refused.
        /// </summary>
        public const int MaxHeaderLength = 4096;

        /// <summary>The largest payload the protocol allows (§3: 1 .. 8 MiB).</summary>
        public const int MaxPayloadLength = 8 * 1024 * 1024;

        /// <summary>ASCII <c>FTP1</c> read as a little-endian u32.</summary>
        public const uint Magic = 0x31505446;

        /// <summary>ASCII <c>MJPG</c> read as a little-endian u32 (the V4L2 fourcc's byte order).</summary>
        public const uint FourccMjpeg = 0x47504A4D;

        /// <summary>Bit 0: <see cref="CaptureNanoseconds"/> is a CLOCK_MONOTONIC stamp. Clear: the frame has no stamp.</summary>
        public const ushort FlagMonotonic = 1;

        /// <summary>Bit 1: the stamp was mapped from the camera's device clock (otherwise the host's time at the SDK callback).</summary>
        public const ushort FlagDeviceClock = 2;

        public readonly ushort HeaderLength;
        public readonly ushort Flags;
        public readonly ushort Width;
        public readonly ushort Height;
        public readonly uint Sequence;
        public readonly long CaptureNanoseconds;
        public readonly int PayloadLength;

        public TapHeader(ushort headerLength, ushort flags, ushort width, ushort height, uint sequence, long captureNanoseconds, int payloadLength)
        {
            HeaderLength = headerLength;
            Flags = flags;
            Width = width;
            Height = height;
            Sequence = sequence;
            CaptureNanoseconds = captureNanoseconds;
            PayloadLength = payloadLength;
        }

        /// <summary>True when bit 0 says the capture stamp is on CLOCK_MONOTONIC.</summary>
        public bool IsMonotonic => (Flags & FlagMonotonic) != 0;

        /// <summary>
        /// Reads the fixed 32 bytes. The <see cref="HeaderLength"/> - 32 bytes after them are the caller's to skip.
        /// </summary>
        public static TapHeaderError TryRead(ReadOnlySpan<byte> bytes, out TapHeader header)
        {
            header = default;
            if (bytes.Length < Size || BinaryPrimitives.ReadUInt32LittleEndian(bytes) != Magic)
            {
                return TapHeaderError.BadMagic;
            }

            ushort headerLength = BinaryPrimitives.ReadUInt16LittleEndian(bytes.Slice(4));
            if (headerLength < Size || headerLength > MaxHeaderLength)
            {
                return TapHeaderError.BadHeaderLength;
            }

            if (BinaryPrimitives.ReadUInt32LittleEndian(bytes.Slice(28)) != FourccMjpeg)
            {
                return TapHeaderError.BadFourcc;
            }

            uint payload = BinaryPrimitives.ReadUInt32LittleEndian(bytes.Slice(24));
            if (payload == 0 || payload > MaxPayloadLength)
            {
                return TapHeaderError.BadPayloadLength;
            }

            ushort width = BinaryPrimitives.ReadUInt16LittleEndian(bytes.Slice(8));
            ushort height = BinaryPrimitives.ReadUInt16LittleEndian(bytes.Slice(10));
            if (width == 0 || height == 0)
            {
                return TapHeaderError.BadSize;
            }

            header = new TapHeader(
                headerLength,
                BinaryPrimitives.ReadUInt16LittleEndian(bytes.Slice(6)),
                width,
                height,
                BinaryPrimitives.ReadUInt32LittleEndian(bytes.Slice(12)),
                (long)BinaryPrimitives.ReadUInt64LittleEndian(bytes.Slice(16)),
                (int)payload);
            return TapHeaderError.None;
        }

        /// <summary>Writes the fixed 32 bytes (the fake service in the tests, and the golden file). Extra header bytes are the caller's.</summary>
        public void Write(Span<byte> bytes)
        {
            if (bytes.Length < Size)
            {
                throw new ArgumentException($"a tap header needs {Size} bytes", nameof(bytes));
            }

            BinaryPrimitives.WriteUInt32LittleEndian(bytes, Magic);
            BinaryPrimitives.WriteUInt16LittleEndian(bytes.Slice(4), HeaderLength);
            BinaryPrimitives.WriteUInt16LittleEndian(bytes.Slice(6), Flags);
            BinaryPrimitives.WriteUInt16LittleEndian(bytes.Slice(8), Width);
            BinaryPrimitives.WriteUInt16LittleEndian(bytes.Slice(10), Height);
            BinaryPrimitives.WriteUInt32LittleEndian(bytes.Slice(12), Sequence);
            BinaryPrimitives.WriteUInt64LittleEndian(bytes.Slice(16), (ulong)CaptureNanoseconds);
            BinaryPrimitives.WriteUInt32LittleEndian(bytes.Slice(24), (uint)PayloadLength);
            BinaryPrimitives.WriteUInt32LittleEndian(bytes.Slice(28), FourccMjpeg);
        }

        public static string Describe(TapHeaderError error) => error switch
        {
            TapHeaderError.BadMagic => "bad magic (not FTP1)",
            TapHeaderError.BadHeaderLength => $"header_len outside {Size}..{MaxHeaderLength}",
            TapHeaderError.BadFourcc => "fourcc is not MJPG",
            TapHeaderError.BadPayloadLength => $"payload_len outside 1..{MaxPayloadLength}",
            TapHeaderError.BadSize => "zero width or height",
            _ => "ok",
        };
    }
}
