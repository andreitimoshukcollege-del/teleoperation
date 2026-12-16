using System;
using System.Buffers.Binary;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.Wire
{
    /// <summary>The scene-scan pipeline's state as the headset is shown it (docs/recon-scan-delivery.md section 2).</summary>
    public enum ReconState : byte
    {
        Idle = 1,

        /// <summary>"New place: scan needed", or a scan waits for something (the reason says what).</summary>
        ScanNeeded = 2,

        /// <summary>The Femto Bolts record, and the arm sweeps if <see cref="ReconFlags.ArmMoves"/>.</summary>
        Scanning = 3,
        Copying = 4,
        Calibrating = 5,
        Building = 6,
        Delivering = 7,

        /// <summary>The offered scan is the new one.</summary>
        Delivered = 8,
        Failed = 9,

        /// <summary>The scene watcher says the scene no longer matches the offered scan.</summary>
        SceneChanged = 10,
    }

    /// <summary>The status's flag bits (u16).</summary>
    [Flags]
    public enum ReconFlags : ushort
    {
        None = 0,

        /// <summary>The camera video is down while the Femto Bolts record.</summary>
        VideoInterrupted = 1 << 0,

        /// <summary>A sweep moves the arm: the headset sends no arm commands while a fresh status has this.</summary>
        ArmMoves = 1 << 1,

        /// <summary>This run was started by the scene watcher or a request, not by the operator at the PC.</summary>
        AutoTriggered = 1 << 2,

        /// <summary>Auto re-scan is on (RobotHost's setting, off at every start).</summary>
        AutoRescan = 1 << 3,

        /// <summary>The scan was already in the folder when this RobotHost started.</summary>
        OfferFromEarlierRun = 1 << 4,

        /// <summary>A pipeline listens for re-scan requests.</summary>
        PipelineListening = 1 << 5,

        /// <summary>The run carries a warning, e.g. a failed Femto check it went on past.</summary>
        Warning = 1 << 6,

        /// <summary>The scene watcher is running and judging the offered scan (its file is fresh and names the offer's sha256).</summary>
        Watching = 1 << 7,

        /// <summary>A session calibration exists, so a Femto-only re-scan can run.</summary>
        CalibrationReady = 1 << 8,
    }

    /// <summary>Why the state is what it is.</summary>
    public enum ReconReason : byte
    {
        None = 0,
        CaptureFailed = 1,
        CopyFailed = 2,
        WristCalibFailed = 3,
        BuildFailed = 4,
        DeliverFailed = 5,
        ScanInvalid = 6,
        Timeout = 7,
        Cancelled = 8,

        /// <summary>With ScanNeeded: a sweep waits for the headset app to close.</summary>
        CloseHeadsetApp = 9,

        /// <summary>With SceneChanged: the ETA counts down to an automatic re-scan.</summary>
        AutoRescanSoon = 10,

        /// <summary>With Failed: a headset took the joint port during the sweep.</summary>
        HeadsetConnected = 11,

        /// <summary>With ScanNeeded: a Femto-only re-scan needs a session calibration first.</summary>
        NoSessionCalibration = 12,
        Other = 255,
    }

    /// <summary>The answer to the last request.</summary>
    public enum ReconOutcome : byte
    {
        None = 0,

        /// <summary>Logged for the pipeline (or, for the auto switch, applied).</summary>
        Accepted = 1,

        /// <summary>The pipeline is already scanning, copying, calibrating, building or delivering.</summary>
        Busy = 2,

        /// <summary>No pipeline listens, or a re-scan has no session calibration.</summary>
        Unavailable = 3,
        Refused = 4,
    }

    /// <summary>What the headset asks of the scan pipeline.</summary>
    public enum ReconOp : byte
    {
        /// <summary>A Femto-only re-scan: no arm motion, the session's calibration.</summary>
        Rescan = 1,
        AutoRescanOff = 2,
        AutoRescanOn = 3,
    }

    /// <summary>
    /// RobotHost's scan status, as built on the host and decoded on the headset. A mutable holder with fixed buffers, so
    /// decoding into one allocates nothing; <see cref="ScanId"/> and <see cref="Text"/> make strings when read.
    /// </summary>
    public sealed class ReconStatus
    {
        public const int Sha256Bytes = 32;
        public const int MaxScanIdLength = 40;
        public const int MaxTextLength = 62;
        public const int MaxChangedParts = 4;
        public const byte NoPart = 0xFF;
        public const ushort Unknown = 0xFFFF;

        private readonly byte[] _sha256 = new byte[Sha256Bytes];
        private readonly byte[] _parts = { NoPart, NoPart, NoPart, NoPart };
        private readonly byte[] _scanId = new byte[MaxScanIdLength];
        private readonly byte[] _text = new byte[MaxTextLength];

        public ReconState State { get; set; } = ReconState.Idle;
        public ReconReason Reason { get; set; }
        public ReconOutcome Outcome { get; set; }
        public ReconFlags Flags { get; set; }

        /// <summary>Seconds in the current stage; <see cref="Unknown"/> when not known.</summary>
        public ushort ElapsedSeconds { get; set; } = Unknown;

        /// <summary>Seconds left in the stage, or of the auto re-scan countdown; <see cref="Unknown"/> when not known.</summary>
        public ushort EtaSeconds { get; set; } = Unknown;

        /// <summary>The sequence of the last request answered (0: none).</summary>
        public uint Sequence { get; set; }

        /// <summary>The UDP port that serves the offered scan's chunks (0: none).</summary>
        public ushort ScanPort { get; set; }

        /// <summary>The offered scan's length in bytes (0: no scan offered).</summary>
        public uint ScanBytes { get; set; }
        public uint ChunkCount { get; set; }
        public long CapturedUtcMs { get; set; }
        public long BuiltUtcMs { get; set; }

        public bool HasOffer => ScanBytes > 0;

        /// <summary>The offered scan's sha256 (32 bytes; zero without an offer).</summary>
        public ReadOnlySpan<byte> Sha256 => _sha256;

        /// <summary>Up to four changed part indices, <see cref="NoPart"/> for none, filled from the front.</summary>
        public ReadOnlySpan<byte> ChangedParts => _parts;

        public int ScanIdLength { get; private set; }
        public int TextLength { get; private set; }

        public string ScanId => Ascii(_scanId, ScanIdLength);
        public string Text => Ascii(_text, TextLength);

        /// <summary>The first 8 bytes of the sha256, little-endian: what the chunk wire names the scan by.</summary>
        public ulong Key => BinaryPrimitives.ReadUInt64LittleEndian(_sha256);

        public void SetSha256(ReadOnlySpan<byte> sha)
        {
            if (sha.Length != Sha256Bytes) throw new ArgumentException("a sha256 is 32 bytes", nameof(sha));
            sha.CopyTo(_sha256);
        }

        public void ClearOffer()
        {
            ScanBytes = 0;
            ChunkCount = 0;
            CapturedUtcMs = 0;
            BuiltUtcMs = 0;
            Array.Clear(_sha256, 0, Sha256Bytes);
            ScanIdLength = 0;
            Array.Clear(_scanId, 0, MaxScanIdLength);
        }

        /// <summary>Sets the changed parts: at most four, each 0..254; the rest are <see cref="NoPart"/>.</summary>
        public void SetChangedParts(ReadOnlySpan<int> parts)
        {
            int n = 0;
            for (int i = 0; i < parts.Length && n < MaxChangedParts; i++)
            {
                if (parts[i] >= 0 && parts[i] < NoPart) _parts[n++] = (byte)parts[i];
            }

            for (int i = n; i < MaxChangedParts; i++) _parts[i] = NoPart;
        }

        /// <summary>The scan's id, clipped to 40 printable ASCII characters (anything else becomes '?').</summary>
        public void SetScanId(string? id) => ScanIdLength = Put(id, _scanId);

        /// <summary>The operator's text, clipped to 62 printable ASCII characters (anything else becomes '?').</summary>
        public void SetText(string? text) => TextLength = Put(text, _text);

        public void CopyFrom(ReconStatus o)
        {
            if (o == null) throw new ArgumentNullException(nameof(o));
            State = o.State;
            Reason = o.Reason;
            Outcome = o.Outcome;
            Flags = o.Flags;
            ElapsedSeconds = o.ElapsedSeconds;
            EtaSeconds = o.EtaSeconds;
            Sequence = o.Sequence;
            ScanPort = o.ScanPort;
            ScanBytes = o.ScanBytes;
            ChunkCount = o.ChunkCount;
            CapturedUtcMs = o.CapturedUtcMs;
            BuiltUtcMs = o.BuiltUtcMs;
            Buffer.BlockCopy(o._sha256, 0, _sha256, 0, Sha256Bytes);
            Buffer.BlockCopy(o._parts, 0, _parts, 0, MaxChangedParts);
            Buffer.BlockCopy(o._scanId, 0, _scanId, 0, MaxScanIdLength);
            Buffer.BlockCopy(o._text, 0, _text, 0, MaxTextLength);
            ScanIdLength = o.ScanIdLength;
            TextLength = o.TextLength;
        }

        /// <summary>Every field the wire carries is the same.</summary>
        public bool SameAs(ReconStatus o)
        {
            if (o == null) return false;
            return State == o.State && Reason == o.Reason && Outcome == o.Outcome && Flags == o.Flags && ElapsedSeconds == o.ElapsedSeconds &&
                EtaSeconds == o.EtaSeconds && Sequence == o.Sequence && ScanPort == o.ScanPort && ScanBytes == o.ScanBytes &&
                ChunkCount == o.ChunkCount && CapturedUtcMs == o.CapturedUtcMs && BuiltUtcMs == o.BuiltUtcMs &&
                ScanIdLength == o.ScanIdLength && TextLength == o.TextLength &&
                _sha256.AsSpan().SequenceEqual(o._sha256) && _parts.AsSpan().SequenceEqual(o._parts) &&
                _scanId.AsSpan(0, ScanIdLength).SequenceEqual(o._scanId.AsSpan(0, ScanIdLength)) &&
                _text.AsSpan(0, TextLength).SequenceEqual(o._text.AsSpan(0, TextLength));
        }

        internal void WriteTo(Span<byte> o)
        {
            _sha256.CopyTo(o.Slice(36));
            _parts.CopyTo(o.Slice(84));
            o[88] = (byte)ScanIdLength;
            o.Slice(89, MaxScanIdLength).Clear();
            _scanId.AsSpan(0, ScanIdLength).CopyTo(o.Slice(89));
            o[129] = (byte)TextLength;
            o.Slice(130, MaxTextLength).Clear();
            _text.AsSpan(0, TextLength).CopyTo(o.Slice(130));
        }

        internal bool ReadFrom(ReadOnlySpan<byte> s)
        {
            int idLength = s[88], textLength = s[129];
            if (idLength > MaxScanIdLength || textLength > MaxTextLength) return false;
            for (int i = 0; i < idLength; i++) if (!Printable(s[89 + i])) return false;
            for (int i = 0; i < textLength; i++) if (!Printable(s[130 + i])) return false;
            s.Slice(36, Sha256Bytes).CopyTo(_sha256);
            s.Slice(84, MaxChangedParts).CopyTo(_parts);
            Array.Clear(_scanId, 0, MaxScanIdLength);
            s.Slice(89, idLength).CopyTo(_scanId);
            Array.Clear(_text, 0, MaxTextLength);
            s.Slice(130, textLength).CopyTo(_text);
            ScanIdLength = idLength;
            TextLength = textLength;
            return true;
        }

        private static bool Printable(byte b) => b >= 0x20 && b < 0x7F;

        private static int Put(string? value, byte[] into)
        {
            Array.Clear(into, 0, into.Length);
            if (value == null) return 0;
            int n = Math.Min(value.Length, into.Length);
            for (int i = 0; i < n; i++)
            {
                char c = value[i];
                into[i] = c >= ' ' && c < (char)0x7F ? (byte)c : (byte)'?';
            }

            return n;
        }

        private static string Ascii(byte[] bytes, int length)
        {
            if (length == 0) return "";
            var chars = new char[length];
            for (int i = 0; i < length; i++) chars[i] = (char)bytes[i];
            return new string(chars);
        }
    }

    /// <summary>
    /// The scene scan's control on the joint port (docs/recon-scan-delivery.md sections 2 and 3), little-endian. Every decoder on
    /// the joint port checks its first byte exactly, so an older peer ignores these; the headset applies them as they arrive.
    /// <list type="table">
    /// <item><term>0x8F status</term><description>RobotHost → headset, 192 bytes: tag, version, state (<see cref="ReconState"/>), reason
    /// (<see cref="ReconReason"/>), outcome of the last request (<see cref="ReconOutcome"/>), reserved, uint16 flags (<see cref="ReconFlags"/>),
    /// uint16 stage elapsed s, uint16 ETA s (0xFFFF unknown), uint32 the last request's sequence, int64 robot send ticks, uint16 scan port,
    /// uint16 reserved, uint32 scan size, uint32 chunk count, 32 bytes sha256, int64 captured_utc_ms, int64 built_utc_ms, 4 changed part
    /// indices (0xFF none), uint8 + 40 bytes scan id, uint8 + 62 bytes text (printable ASCII, zero padded). Once a second and on change,
    /// while the joint stream is subscribed.</description></item>
    /// <item><term>0x90 request</term><description>headset → RobotHost, 16 bytes: tag, version, op (<see cref="ReconOp"/>), reserved,
    /// uint32 sequence (not 0), int64 operator send ticks. Re-sent every 0.25 s until the status echoes the sequence, given up after 2 s.</description></item>
    /// </list>
    /// Allocation-free.
    /// </summary>
    public static class ReconScanCodec
    {
        public const byte StatusTag = 0x8F;
        public const byte RequestTag = 0x90;
        public const byte Version = 1;
        public const int StatusBytes = 192;
        public const int RequestBytes = 16;

        public static bool TryEncodeStatus(ReconStatus s, long robotSendTicks, Span<byte> output, out int written)
        {
            written = 0;
            if (s == null || output.Length < StatusBytes || s.State < ReconState.Idle || s.State > ReconState.SceneChanged) return false;
            Span<byte> o = output.Slice(0, StatusBytes);
            o[0] = StatusTag;
            o[1] = Version;
            o[2] = (byte)s.State;
            o[3] = (byte)s.Reason;
            o[4] = (byte)s.Outcome;
            o[5] = 0;
            BinaryPrimitives.WriteUInt16LittleEndian(o.Slice(6), (ushort)s.Flags);
            BinaryPrimitives.WriteUInt16LittleEndian(o.Slice(8), s.ElapsedSeconds);
            BinaryPrimitives.WriteUInt16LittleEndian(o.Slice(10), s.EtaSeconds);
            BinaryPrimitives.WriteUInt32LittleEndian(o.Slice(12), s.Sequence);
            BinaryPrimitives.WriteInt64LittleEndian(o.Slice(16), robotSendTicks);
            BinaryPrimitives.WriteUInt16LittleEndian(o.Slice(24), s.ScanPort);
            BinaryPrimitives.WriteUInt16LittleEndian(o.Slice(26), 0);
            BinaryPrimitives.WriteUInt32LittleEndian(o.Slice(28), s.ScanBytes);
            BinaryPrimitives.WriteUInt32LittleEndian(o.Slice(32), s.ChunkCount);
            BinaryPrimitives.WriteInt64LittleEndian(o.Slice(68), s.CapturedUtcMs);
            BinaryPrimitives.WriteInt64LittleEndian(o.Slice(76), s.BuiltUtcMs);
            s.WriteTo(o);
            written = StatusBytes;
            return true;
        }

        /// <summary>Decodes into <paramref name="into"/>; on false it is left as it was.</summary>
        public static bool TryDecodeStatus(ReadOnlySpan<byte> source, ReconStatus into, out long robotSendTicks)
        {
            robotSendTicks = 0;
            if (into == null || source.Length != StatusBytes || source[0] != StatusTag || source[1] != Version) return false;
            if (source[2] < (byte)ReconState.Idle || source[2] > (byte)ReconState.SceneChanged) return false;
            if (source[88] > ReconStatus.MaxScanIdLength || source[129] > ReconStatus.MaxTextLength) return false;
            if (!into.ReadFrom(source)) return false;
            into.State = (ReconState)source[2];
            into.Reason = (ReconReason)source[3];
            into.Outcome = (ReconOutcome)source[4];
            into.Flags = (ReconFlags)BinaryPrimitives.ReadUInt16LittleEndian(source.Slice(6));
            into.ElapsedSeconds = BinaryPrimitives.ReadUInt16LittleEndian(source.Slice(8));
            into.EtaSeconds = BinaryPrimitives.ReadUInt16LittleEndian(source.Slice(10));
            into.Sequence = BinaryPrimitives.ReadUInt32LittleEndian(source.Slice(12));
            robotSendTicks = BinaryPrimitives.ReadInt64LittleEndian(source.Slice(16));
            into.ScanPort = BinaryPrimitives.ReadUInt16LittleEndian(source.Slice(24));
            into.ScanBytes = BinaryPrimitives.ReadUInt32LittleEndian(source.Slice(28));
            into.ChunkCount = BinaryPrimitives.ReadUInt32LittleEndian(source.Slice(32));
            into.CapturedUtcMs = BinaryPrimitives.ReadInt64LittleEndian(source.Slice(68));
            into.BuiltUtcMs = BinaryPrimitives.ReadInt64LittleEndian(source.Slice(76));
            return true;
        }

        public static bool TryEncodeRequest(ReconOp op, uint sequence, long operatorSendTicks, Span<byte> output, out int written)
        {
            written = 0;
            if (output.Length < RequestBytes || sequence == 0 || op < ReconOp.Rescan || op > ReconOp.AutoRescanOn) return false;
            output[0] = RequestTag;
            output[1] = Version;
            output[2] = (byte)op;
            output[3] = 0;
            BinaryPrimitives.WriteUInt32LittleEndian(output.Slice(4), sequence);
            BinaryPrimitives.WriteInt64LittleEndian(output.Slice(8), operatorSendTicks);
            written = RequestBytes;
            return true;
        }

        /// <summary>
        /// A request. An unknown op still decodes (<paramref name="op"/> carries its byte) so RobotHost can answer it with
        /// <see cref="ReconOutcome.Refused"/>; check <see cref="IsKnownOp"/>.
        /// </summary>
        public static bool TryDecodeRequest(ReadOnlySpan<byte> source, out ReconOp op, out uint sequence, out long operatorSendTicks)
        {
            op = 0;
            sequence = 0;
            operatorSendTicks = 0;
            if (source.Length != RequestBytes || source[0] != RequestTag || source[1] != Version) return false;
            uint seq = BinaryPrimitives.ReadUInt32LittleEndian(source.Slice(4));
            if (seq == 0) return false;
            op = (ReconOp)source[2];
            sequence = seq;
            operatorSendTicks = BinaryPrimitives.ReadInt64LittleEndian(source.Slice(8));
            return true;
        }

        public static bool IsKnownOp(ReconOp op) => op >= ReconOp.Rescan && op <= ReconOp.AutoRescanOn;

        public static uint ChunkCountFor(uint size) => (uint)((size + (ulong)ReconChunkCodec.ChunkPayloadBytes - 1) / (ulong)ReconChunkCodec.ChunkPayloadBytes);
    }
}
