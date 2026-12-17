using System;
using System.Buffers.Binary;

// C# 9: block-scoped namespace only. File-scoped namespaces (namespace X;) are C# 10
// and will not compile in Unity 2022.3.
namespace Teleop.Core.Camera
{
    /// <summary>
    /// The viewer's keepalive (docs/adr/0014-camera-frame-downlink.md §2): sent to the camera sender
    /// about once a second. The sender streams to the source of the most recent one and stops when
    /// none has arrived for a while, so it never pushes video at a viewer who has gone.
    ///
    /// <code>
    ///  0  u16  magic 0x5343 ("CS" on the wire)
    ///  2  u8   version
    ///  3  u16  maxFramesPerSecond  (0 = the sender's default)
    ///  5  i64  sendTicks           (viewer's clock; diagnostic only)
    /// </code>
    ///
    /// <para>Version 2 (ADR 0014 amendment 7) adds one byte, the subscriber's role, so that a second
    /// viewer can watch without taking the stream from the first:</para>
    /// <code>
    ///  0  u16  magic 0x5343
    ///  2  u8   version 2
    ///  3  u16  maxFramesPerSecond
    ///  5  i64  sendTicks
    /// 13  u8   role  (0 = primary, the same as version 1; 1 = observer)
    /// </code>
    /// <para>A primary is what every version-1 keepalive is: the newest one wins the stream. An observer
    /// gets copies of frames at no more than <see cref="ObserverMaxFramesPerSecond"/>, never displaces
    /// the primary and is never counted as one. A sender older than version 2 ignores the datagram, so an
    /// observer on an old sender receives nothing (and says so) rather than taking the stream over.</para>
    /// </summary>
    public sealed class CameraSubscribeCodec
    {
        public const ushort Magic = 0x5343;
        public const byte Version = 1;
        public const int EncodedSize = 13;
        public const byte RoleVersion = 2;
        public const int RoleEncodedSize = 14;
        public const byte RolePrimary = 0;
        public const byte RoleObserver = 1;

        /// <summary>The highest rate an observer is sent, and its rate when it asks for 0 (the sender's default).</summary>
        public const ushort ObserverMaxFramesPerSecond = 2;

        public bool TryEncode(ushort maxFramesPerSecond, long sendTicks, Span<byte> destination, out int bytesWritten)
        {
            if (destination.Length < EncodedSize)
            {
                bytesWritten = EncodedSize;
                return false;
            }

            BinaryPrimitives.WriteUInt16LittleEndian(destination.Slice(0, 2), Magic);
            destination[2] = Version;
            BinaryPrimitives.WriteUInt16LittleEndian(destination.Slice(3, 2), maxFramesPerSecond);
            BinaryPrimitives.WriteInt64LittleEndian(destination.Slice(5, 8), sendTicks);
            bytesWritten = EncodedSize;
            return true;
        }

        /// <summary>A version-2 keepalive carrying <paramref name="role"/> (<see cref="RolePrimary"/> or <see cref="RoleObserver"/>).</summary>
        public bool TryEncodeWithRole(ushort maxFramesPerSecond, long sendTicks, byte role, Span<byte> destination, out int bytesWritten)
        {
            if (destination.Length < RoleEncodedSize || role > RoleObserver)
            {
                bytesWritten = RoleEncodedSize;
                return false;
            }

            BinaryPrimitives.WriteUInt16LittleEndian(destination.Slice(0, 2), Magic);
            destination[2] = RoleVersion;
            BinaryPrimitives.WriteUInt16LittleEndian(destination.Slice(3, 2), maxFramesPerSecond);
            BinaryPrimitives.WriteInt64LittleEndian(destination.Slice(5, 8), sendTicks);
            destination[13] = role;
            bytesWritten = RoleEncodedSize;
            return true;
        }

        /// <summary>
        /// Either version: a version-1 keepalive is a primary. A version-2 one with a role this code does
        /// not know is rejected, so a later role is never mistaken for a primary.
        /// </summary>
        public bool TryDecodeWithRole(ReadOnlySpan<byte> datagram, out ushort maxFramesPerSecond, out long sendTicks, out byte role)
        {
            role = RolePrimary;
            if (datagram.Length == RoleEncodedSize &&
                BinaryPrimitives.ReadUInt16LittleEndian(datagram.Slice(0, 2)) == Magic &&
                datagram[2] == RoleVersion &&
                datagram[13] <= RoleObserver)
            {
                maxFramesPerSecond = BinaryPrimitives.ReadUInt16LittleEndian(datagram.Slice(3, 2));
                sendTicks = BinaryPrimitives.ReadInt64LittleEndian(datagram.Slice(5, 8));
                role = datagram[13];
                return true;
            }

            return TryDecodeVersion1(datagram, out maxFramesPerSecond, out sendTicks);
        }

        /// <summary>Primaries only, of either version: an observer's keepalive returns false here.</summary>
        public bool TryDecode(ReadOnlySpan<byte> datagram, out ushort maxFramesPerSecond, out long sendTicks)
        {
            return TryDecodeWithRole(datagram, out maxFramesPerSecond, out sendTicks, out byte role) && role == RolePrimary;
        }

        private static bool TryDecodeVersion1(ReadOnlySpan<byte> datagram, out ushort maxFramesPerSecond, out long sendTicks)
        {
            maxFramesPerSecond = 0;
            sendTicks = 0;
            if (datagram.Length != EncodedSize ||
                BinaryPrimitives.ReadUInt16LittleEndian(datagram.Slice(0, 2)) != Magic ||
                datagram[2] != Version)
            {
                return false;
            }

            maxFramesPerSecond = BinaryPrimitives.ReadUInt16LittleEndian(datagram.Slice(3, 2));
            sendTicks = BinaryPrimitives.ReadInt64LittleEndian(datagram.Slice(5, 8));
            return true;
        }
    }
}
