using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Security.Cryptography;
using System.Text.Json;
using Teleop.Core.Reconstruction;
using Teleop.RobotArm.World;
using Teleop.RobotHost.Live;
using Teleop.RobotHost.Recon;

namespace Teleop.RobotHost.World
{
    /// <summary>A scan that cannot be a world. The message says what to do about it.</summary>
    public sealed class ScanWorldException : Exception
    {
        public ScanWorldException(string message) : base(message)
        {
        }
    }

    /// <summary>
    /// A scanned table as RobotHost's world (docs/adr/0041): the scan file, whole and checked by Core's decoder, and the movable things
    /// its manifest's <c>physics</c> blocks name (docs/recon-scan-format.md). The simulation reads the same file and checks the shapes;
    /// here only what RobotHost needs is read: ids, names, middles, sizes, masses. The refusals are the simulation's own
    /// (robot/isaac/teleop_isaac/scan_world.py), so a file one side takes the other takes too. The file's sha256 names the world.
    /// </summary>
    public sealed class ScanWorldFile
    {
        public const int BlocksVersion = 1;
        public const double MaxTiltDegrees = 5.0;
        public const double MaxStartMetres = 0.002;

        /// <summary>A movable thing's place in the file's table is below this, so its id (place + 1) stays below 200.</summary>
        public const int MaxThingPlace = 199;

        public const string AddBlocks = "python -m teleop_recon physics <scan.tscan> -o <new.tscan> (in robot/recon)";

        private ScanWorldFile(string path, WorldScene scene, byte[] sha256, ReconScan scan)
        {
            Parts = LiveReportReader.Parts(scan);
            ManifestJson = scan.ManifestJson;
            Path = path;
            Scene = scene;
            Sha256 = sha256;
        }

        public string Path { get; }
        public WorldScene Scene { get; }
        public byte[] Sha256 { get; }

        /// <summary>Every part of the file, solid or not, as the live scan's reports name them.</summary>
        public LiveScanPart[] Parts { get; }
        public string ManifestJson { get; }

        /// <summary>Reads and checks the scan. Throws <see cref="ScanWorldException"/>, whatever is wrong with it.</summary>
        public static ScanWorldFile Load(string path, string robotProfile)
        {
            byte[] bytes;
            try
            {
                bytes = File.ReadAllBytes(path);
            }
            catch (Exception e) when (e is IOException or UnauthorizedAccessException)
            {
                throw new ScanWorldException($"{path} cannot be read: {e.Message}");
            }

            return Parse(path, bytes, robotProfile);
        }

        internal static ScanWorldFile Parse(string path, byte[] bytes, string robotProfile)
        {
            ReconScan scan;
            try
            {
                scan = ReconScanDecoder.Decode(bytes);
            }
            catch (ReconScanFormatException e)
            {
                throw new ScanWorldException($"{path} is not a scan file this RobotHost reads: {e.Message}");
            }

            using JsonDocument manifest = JsonDocument.Parse(scan.ManifestJson);
            return new ScanWorldFile(path, Read(path, scan, manifest.RootElement, robotProfile), SHA256.HashData(bytes), scan);
        }

        /// <summary>
        /// Refuses unless the recon folder offers the headset this very file: a headset that draws another scan than the one simulated
        /// would show the things in the wrong places.
        /// </summary>
        public void RequireOffered(string reconDir)
        {
            string offered = System.IO.Path.Combine(reconDir, ReconFolder.ScanFile);
            string what = $"the headset would draw another scan than the one simulated: copy {Path} to {offered} and start again";
            byte[] sha;
            try
            {
                sha = SHA256.HashData(File.ReadAllBytes(offered));
            }
            catch (Exception e) when (e is IOException or UnauthorizedAccessException)
            {
                throw new ScanWorldException($"{offered} cannot be read; {what}");
            }

            if (!sha.AsSpan().SequenceEqual(Sha256)) throw new ScanWorldException($"{offered} is another file (sha256 {Short(sha)}, the world's is {Short(Sha256)}); {what}");
        }

        /// <summary>Refuses unless the simulation built its world from this very file.</summary>
        public void RequireSimulated(bool hasWorld, ReadOnlySpan<byte> worldSha256)
        {
            if (!hasWorld) throw new ScanWorldException($"the simulation has no world: start the Isaac bridge with --scan {Path}");
            if (!worldSha256.SequenceEqual(Sha256))
            {
                throw new ScanWorldException($"the simulation runs another file (sha256 {Short(worldSha256)}, {Path} is {Short(Sha256)}): start the Isaac bridge and RobotHost with the same scan");
            }
        }

        internal static string Short(ReadOnlySpan<byte> sha) => Convert.ToHexString(sha).ToLowerInvariant()[..12];

        private static WorldScene Read(string path, ReconScan scan, JsonElement manifest, string robotProfile)
        {
            string again = $"write the blocks again: {AddBlocks}";
            if (!TryObject(manifest, "physics", out JsonElement whole))
            {
                throw new ScanWorldException($"{path} has no physics blocks, so nothing in it is solid; add them with: {AddBlocks}");
            }

            if (!whole.TryGetProperty("version", out JsonElement version) || version.ValueKind != JsonValueKind.Number || version.GetDouble() != BlocksVersion)
            {
                throw new ScanWorldException($"{path}: physics blocks version {(version.ValueKind == JsonValueKind.Undefined ? "missing" : version.GetRawText())}, this RobotHost reads " +
                    $"{BlocksVersion}; use RobotHost and the tool of one commit, or {again}");
            }

            if (scan.Frame != "base_link") throw new ScanWorldException($"{path} is in the frame '{scan.Frame}', not base_link; build the scan again");
            double[]? n = TryObject(whole, "table", out JsonElement table) ? Numbers(table, "normal") : null;
            if (n == null) throw new ScanWorldException($"{path}: the table's normal is not 3 numbers; {again}");
            double length = Math.Sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
            double tilt = length > 0 ? Math.Acos(Math.Clamp(n[2] / length, -1, 1)) * 180 / Math.PI : 180;
            if (Math.Abs(length - 1) > 1e-3 || tilt > MaxTiltDegrees)
            {
                throw new ScanWorldException(string.Create(CultureInfo.InvariantCulture,
                    $"{path}: the table's plane is wrong: its normal is {tilt:0.0} degrees off base_link's z (at most {MaxTiltDegrees}); build the scan again"));
            }

            var places = new Dictionary<string, int>(StringComparer.Ordinal);
            for (int k = 0; k < scan.Parts.Count; k++) places[scan.Parts[k].Name] = k;
            var things = new List<ScannedThing>();
            if (TryObject(manifest, "part_meta", out JsonElement metas))
            {
                foreach (JsonProperty meta in metas.EnumerateObject())
                {
                    if (!TryObject(meta.Value, "physics", out JsonElement block)) continue;
                    if (!places.TryGetValue(meta.Name, out int k)) throw new ScanWorldException($"{path}: physics block of '{meta.Name}', which is no part of the file; {again}");
                    string what = $"{path}: {meta.Name}";
                    bool movable = block.TryGetProperty("movable", out JsonElement m) && m.ValueKind == JsonValueKind.True;
                    if (movable && k >= MaxThingPlace)
                    {
                        throw new ScanWorldException($"{what} is part {k} of the file; a movable thing must be among the first {MaxThingPlace}: build the scan again with its things first");
                    }

                    if (k + 1 > byte.MaxValue) throw new ScanWorldException($"{what} is part {k} of the file; a solid part must be among the first 255: build the scan again");
                    if (!block.TryGetProperty("pieces", out JsonElement pieces) || pieces.ValueKind != JsonValueKind.Array || pieces.GetArrayLength() == 0)
                    {
                        throw new ScanWorldException($"{what} has no collision pieces; {again}");
                    }

                    if (!movable) continue;
                    if (!block.TryGetProperty("mass_kg", out JsonElement mass) || mass.ValueKind != JsonValueKind.Number || !(mass.GetDouble() > 0) || !double.IsFinite(mass.GetDouble()))
                    {
                        throw new ScanWorldException($"{what} has no mass; {again}");
                    }

                    double[]? start = block.TryGetProperty("start", out _) ? Numbers(block, "start") : new double[3];
                    if (start == null) throw new ScanWorldException($"{what}: the start offset is not 3 numbers; {again}");
                    double off = Math.Sqrt(start.Sum(v => v * v));
                    if (off > MaxStartMetres + 1e-5) // the file's numbers are rounded to 0.01 mm
                    {
                        throw new ScanWorldException(string.Create(CultureInfo.InvariantCulture,
                            $"{what} starts {off * 1000:0.0} mm from where it was scanned, more than {MaxStartMetres * 1000:0.#} mm; {again}"));
                    }

                    Vector3 lo = scan.Parts[k].BoundsMin, hi = scan.Parts[k].BoundsMax;
                    things.Add(new ScannedThing((byte)(k + 1), meta.Name, ((double)lo.X + hi.X) / 2, ((double)lo.Y + hi.Y) / 2, ((double)lo.Z + hi.Z) / 2,
                        (double)hi.X - lo.X, (double)hi.Y - lo.Y, (double)hi.Z - lo.Z, mass.GetDouble()));
                }
            }

            if (things.Count > WorldScene.MaxObjects) throw new ScanWorldException($"{path} has {things.Count} movable things, more than {WorldScene.MaxObjects}; build the scan with fewer");
            string name = scan.ScanId.Length > 0 ? scan.ScanId : System.IO.Path.GetFileNameWithoutExtension(path);
            return WorldScene.OfScan(name, robotProfile, things.OrderBy(t => t.Id).ToArray());
        }

        private static bool TryObject(JsonElement parent, string key, out JsonElement value)
        {
            value = default;
            return parent.ValueKind == JsonValueKind.Object && parent.TryGetProperty(key, out value) && value.ValueKind == JsonValueKind.Object;
        }

        /// <summary>Three finite numbers, or null.</summary>
        private static double[]? Numbers(JsonElement parent, string key)
        {
            if (!parent.TryGetProperty(key, out JsonElement a) || a.ValueKind != JsonValueKind.Array || a.GetArrayLength() != 3) return null;
            var v = new double[3];
            for (int i = 0; i < 3; i++)
            {
                if (a[i].ValueKind != JsonValueKind.Number || !double.IsFinite(v[i] = a[i].GetDouble())) return null;
            }

            return v;
        }
    }
}
