using System;
using System.IO;
using Teleop.Core.Reconstruction;
using Teleop.RobotArm.Wire;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.Bridge
{
    /// <summary>One extra part's file, decoded and ready for upload. Never changed once made.</summary>
    public sealed class ScanExtraShape
    {
        internal ScanExtraShape(ulong key, ReconScanPart part, ReconPreparedPart prepared)
        {
            Key = key;
            Part = part;
            Prepared = prepared;
        }

        /// <summary>The file's name on the scan port (<see cref="ExtraPart.Key"/>).</summary>
        public ulong Key { get; }
        public ReconScanPart Part { get; }
        internal ReconPreparedPart Prepared { get; }
    }

    /// <summary>
    /// The shapes of the things the live scan has added to the simulated table (docs/adr/0041 section 11), by id, in memory only:
    /// <see cref="ReconScanNetLink"/> fetches and puts them in, <see cref="ScanWorldTwin"/> draws them. <see cref="Decode"/> may run on
    /// any thread; the rest belongs to the main thread.
    /// </summary>
    public sealed class ScanExtraShapes
    {
        private readonly ScanExtraShape[] _shapes = new ScanExtraShape[ExtraPartsCodec.MaxId - ExtraPartsCodec.MinId + 1];

        /// <summary>The newest shape of extra part <paramref name="id"/>, or null.</summary>
        public ScanExtraShape this[int id] => _shapes[id - ExtraPartsCodec.MinId];

        public void Put(byte id, ScanExtraShape shape) => _shapes[id - ExtraPartsCodec.MinId] = shape;

        /// <summary>Another scan is drawn, or none is simulated: the ids mean nothing any more.</summary>
        public void Clear() => Array.Clear(_shapes, 0, _shapes.Length);

        /// <summary>Reads a scan file with exactly one part, in the robot's base frame like the scan itself; throws for any other.</summary>
        public static ScanExtraShape Decode(ulong key, byte[] file)
        {
            ReconScan scan = ReconScanDecoder.Decode(file);
            if (scan.Parts.Count != 1) throw new InvalidDataException($"an extra part's file has one part, not {scan.Parts.Count}");
            if (scan.Frame != "base_link") throw new InvalidDataException($"an extra part's file is in base_link, not '{scan.Frame}'");
            ReconScanPart part = scan.Parts[0];
            ReconPreparedPart prepared = ReconSceneMeshes.Prepare(part, ReconPartMeta.KindOf(part.Name, ReconPartMeta.Kinds(scan.ManifestJson)));
            if (prepared.Room) throw new InvalidDataException("an extra part is a thing on the table, not a part of the room");
            prepared.FileIndex = -1; // none of the scan's own
            return new ScanExtraShape(key, part, prepared);
        }
    }
}
