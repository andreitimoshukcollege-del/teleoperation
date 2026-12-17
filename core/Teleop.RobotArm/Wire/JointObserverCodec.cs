using System;
using System.Buffers.Binary;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.Wire
{
    /// <summary>Why RobotHost refuses an observer.</summary>
    public enum ObserverRefusal : byte
    {
        /// <summary>The keepalive's version is not the one RobotHost speaks (the refusal carries RobotHost's).</summary>
        UnknownVersion = 1,

        /// <summary>Another observer's keepalive took the one slot.</summary>
        Displaced = 2,
    }

    /// <summary>
    /// The joint-state observer (docs/adr/0018 amendment 2026-12-16, docs/recon-scan-delivery.md section 5): a second, read-only
    /// listener on its own UDP port (6010, 100 more per Isaac twin), so it never takes the joint port's stream from the headset.
    /// Little-endian.
    /// <list type="table">
    /// <item><term>0x95 observe</term><description>observer → RobotHost, 20 bytes: tag, version, uint8 rate Hz (1..10; RobotHost clamps),
    /// uint8 reserved, int64 observer send ticks, int64 observer ticks per second. About once a second; lapses after 3 s.</description></item>
    /// <item><term>frames</term><description>RobotHost → observer: <see cref="JointStateCodec"/> version 1 frames, byte for byte as on the
    /// joint port, echoing the observer's ticks.</description></item>
    /// <item><term>0x96 refuse</term><description>RobotHost → observer, 4 bytes: tag, the version RobotHost speaks, reason
    /// (<see cref="ObserverRefusal"/>), reserved.</description></item>
    /// </list>
    /// A keepalive is decoded leniently on version (<see cref="TryDecodeObserve"/> reports it), so RobotHost can refuse another version.
    /// Allocation-free.
    /// </summary>
    public static class JointObserverCodec
    {
        public const byte ObserveTag = 0x95;
        public const byte RefuseTag = 0x96;
        public const byte Version = 1;
        public const int ObserveBytes = 20;
        public const int RefuseBytes = 4;
        public const int MaxRateHz = 10;

        public static bool TryEncodeObserve(int rateHz, long observerSendTicks, long observerTicksPerSecond, Span<byte> output, out int written) =>
            TryEncodeObserve(Version, rateHz, observerSendTicks, observerTicksPerSecond, output, out written);

        /// <summary>A keepalive of any version: for tests of how RobotHost answers one it does not speak.</summary>
        public static bool TryEncodeObserve(byte version, int rateHz, long observerSendTicks, long observerTicksPerSecond, Span<byte> output, out int written)
        {
            written = 0;
            if (output.Length < ObserveBytes || rateHz < 1 || rateHz > 255 || observerTicksPerSecond <= 0) return false;
            output[0] = ObserveTag;
            output[1] = version;
            output[2] = (byte)rateHz;
            output[3] = 0;
            BinaryPrimitives.WriteInt64LittleEndian(output.Slice(4), observerSendTicks);
            BinaryPrimitives.WriteInt64LittleEndian(output.Slice(12), observerTicksPerSecond);
            written = ObserveBytes;
            return true;
        }

        /// <summary>
        /// A keepalive. True for any version with the tag (the caller refuses one that is not <see cref="Version"/>); the fields are
        /// read only for version 1. <paramref name="rateHz"/> comes back clamped to 1..<see cref="MaxRateHz"/>.
        /// </summary>
        public static bool TryDecodeObserve(ReadOnlySpan<byte> source, out byte version, out int rateHz, out long observerSendTicks, out long observerTicksPerSecond)
        {
            version = 0;
            rateHz = 0;
            observerSendTicks = 0;
            observerTicksPerSecond = 0;
            if (source.Length < 2 || source[0] != ObserveTag) return false;
            version = source[1];
            if (version != Version) return true;
            if (source.Length != ObserveBytes) return false;
            long tps = BinaryPrimitives.ReadInt64LittleEndian(source.Slice(12));
            if (tps <= 0) return false;
            rateHz = Math.Max(1, Math.Min(MaxRateHz, (int)source[2]));
            observerSendTicks = BinaryPrimitives.ReadInt64LittleEndian(source.Slice(4));
            observerTicksPerSecond = tps;
            return true;
        }

        public static bool TryEncodeRefuse(ObserverRefusal reason, Span<byte> output, out int written)
        {
            written = 0;
            if (output.Length < RefuseBytes) return false;
            output[0] = RefuseTag;
            output[1] = Version;
            output[2] = (byte)reason;
            output[3] = 0;
            written = RefuseBytes;
            return true;
        }

        public static bool TryDecodeRefuse(ReadOnlySpan<byte> source, out byte hostVersion, out ObserverRefusal reason)
        {
            hostVersion = 0;
            reason = 0;
            if (source.Length != RefuseBytes || source[0] != RefuseTag) return false;
            hostVersion = source[1];
            reason = (ObserverRefusal)source[2];
            return true;
        }
    }
}
